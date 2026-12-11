use libc::sysctlbyname;
use nix::errno::Errno;
use std::ffi::{CStr, CString, c_int, c_short, c_ulong, c_void};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};

mod devd;
mod nv;

pub(crate) use devd::DevdSocket;
pub(crate) use nv::{NvList, NvRef};

// FreeBSD libc entry points missing from the Rust bindings.
unsafe extern "C" {
    fn kqueue1(flags: c_int) -> c_int;
    fn fdevname_r(fd: c_int, buf: *mut libc::c_char, len: c_int) -> *mut libc::c_char;
}

pub(crate) struct LibcFd(OwnedFd);

impl LibcFd {
    pub(crate) fn open(path: &CStr, flags: c_int) -> Option<Self> {
        let fd = unsafe { libc::open(path.as_ptr(), flags | libc::O_CLOEXEC, 0) };
        (fd != -1).then(|| unsafe { Self::from_raw(fd) })
    }

    /// Take ownership of an existing descriptor.
    ///
    /// # Safety
    /// `fd` must be open and exclusively transferred to the returned owner.
    pub(crate) unsafe fn from_raw(fd: RawFd) -> Self {
        assert!(fd >= 0);
        Self(unsafe { OwnedFd::from_raw_fd(fd) })
    }

    pub(crate) fn raw(&self) -> RawFd {
        self.0.as_raw_fd()
    }

    pub(super) fn device_name(&self) -> Option<String> {
        let mut buf = [0; libc::NAME_MAX as usize + 1];
        let name = unsafe { fdevname_r(self.raw(), buf.as_mut_ptr(), buf.len() as c_int) };
        if name.is_null() {
            return None;
        }
        unsafe { CStr::from_ptr(name) }
            .to_str()
            .ok()
            .map(str::to_owned)
    }

    pub(crate) fn read(&self, buffer: &mut [u8]) -> Result<usize, Errno> {
        nix::unistd::read(&self.0, buffer)
    }

    pub(crate) fn write(&self, buffer: &[u8]) -> Result<usize, Errno> {
        nix::unistd::write(&self.0, buffer)
    }

    pub(crate) fn poll(&self, events: c_short, timeout_ms: c_int) -> Result<c_short, Errno> {
        let mut pollfd = libc::pollfd {
            fd: self.raw(),
            events,
            revents: 0,
        };
        if unsafe { libc::poll(&mut pollfd, 1, timeout_ms) } < 0 {
            Err(Errno::last())
        } else {
            Ok(pollfd.revents)
        }
    }

    pub(crate) fn kqueue() -> Result<Self, Errno> {
        let fd = Errno::result(unsafe { kqueue1(libc::O_CLOEXEC) })?;
        Ok(unsafe { Self::from_raw(fd) })
    }
}

#[cfg(debug_assertions)]
pub(crate) fn monotonic_time_ns() -> u64 {
    let mut now = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    assert_ne!(
        unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut now) },
        -1
    );
    (now.tv_sec * libspa::sys::SPA_NSEC_PER_SEC as i64 + now.tv_nsec) as u64
}

/// A C-compatible plain-data type that an ioctl may initialize byte-for-byte.
///
/// # Safety
/// Implementors must be `Copy`, contain no references or drop state, accept
/// the all-zero value and every bit pattern the kernel can return, and have
/// the exact C layout encoded by the corresponding ioctl request.
pub(crate) unsafe trait IoctlPod: Copy {}

unsafe impl IoctlPod for c_int {}

pub(crate) fn ioctl_zeroed<T: IoctlPod>() -> T {
    // IoctlPod requires the all-zero value to be valid.
    unsafe { std::mem::zeroed() }
}

pub(crate) fn ioctl_int(fd: c_int, req: c_ulong, value: c_int) -> Option<c_int> {
    unsafe { ioctl_value(fd, req, value) }
}

/// Pass an initialized POD value through an ioctl that may update it.
///
/// # Safety
/// `req` must address exactly `T` and may not retain the pointer.
pub(crate) unsafe fn ioctl_value<T: IoctlPod>(fd: c_int, req: c_ulong, mut value: T) -> Option<T> {
    (unsafe { libc::ioctl(fd, req, &mut value) } != -1).then_some(value)
}

/// Read a POD value fully initialized by an ioctl.
///
/// # Safety
/// `req` must address exactly `T`, fully initialize it on success, and not
/// retain the pointer.
pub(crate) unsafe fn ioctl_read<T: IoctlPod>(fd: c_int, req: c_ulong) -> Option<T> {
    let mut value = std::mem::MaybeUninit::<T>::uninit();
    if unsafe { libc::ioctl(fd, req, value.as_mut_ptr()) } == -1 {
        None
    } else {
        Some(unsafe { value.assume_init() })
    }
}

// the shared read-only sysctlbyname shape (no new value): `buf` may be null
// for a size probe, `len` is in/out. Callers pass a `buf` valid for `len`
// bytes (or null).
unsafe fn sysctl_read(name: &CStr, buf: *mut c_void, len: &mut usize) -> Result<(), Errno> {
    if unsafe { sysctlbyname(name.as_ptr(), buf, len, std::ptr::null(), 0) } == -1 {
        return Err(Errno::last());
    }
    Ok(())
}

// a NUL-terminated sysctl name
pub(crate) struct SysctlName(CString);

impl From<&str> for SysctlName {
    fn from(str: &str) -> Self {
        SysctlName(CString::new(str).unwrap())
    }
}

impl From<String> for SysctlName {
    fn from(str: String) -> Self {
        SysctlName(CString::new(str).unwrap())
    }
}

pub(crate) struct SysctlReader {
    scratch_buffer: Vec<u8>,
}

impl SysctlReader {
    pub(crate) fn new() -> Self {
        Self {
            scratch_buffer: Vec::with_capacity(32),
        }
    }

    pub(crate) fn read_string<T: Into<SysctlName>>(
        &mut self,
        name: T,
        max_len: usize,
    ) -> Result<String, Errno> {
        let SysctlName(name) = name.into();

        let mut len = 0;
        unsafe { sysctl_read(&name, std::ptr::null_mut(), &mut len) }?;

        if len > max_len {
            return Err(Errno::ENOMEM);
        }

        if len == 0 {
            return Ok("".to_string());
        }

        self.scratch_buffer.resize(len, 0);
        unsafe { sysctl_read(&name, self.scratch_buffer.as_mut_ptr().cast(), &mut len) }?;

        // classic string sysctls (e.g. kern.ostype) count the terminating NUL
        // in the returned length; device-tree ones don't - trim either way, or
        // the NUL poisons map keys and C-string conversions downstream
        let mut bytes = &self.scratch_buffer[0..len];
        while let [head @ .., 0] = bytes {
            bytes = head;
        }
        Ok(String::from_utf8_lossy(bytes).to_string())
    }

    pub(crate) fn read_u32<T: Into<SysctlName>>(&self, name: T) -> Result<u32, Errno> {
        let SysctlName(name) = name.into();
        let mut value: u32 = 0;
        let mut len = size_of::<u32>();
        unsafe { sysctl_read(&name, std::ptr::from_mut(&mut value).cast(), &mut len) }?;
        Ok(value)
    }
}

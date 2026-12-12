//! Native descriptor transport for stream and lifecycle tests.
//!
//! A nonblocking pipe exercises real syscall backpressure without requiring a
//! sound device or native controls. Pipe capacity and partial-write behavior
//! vary across kernels, so tests needing exact write lengths use the buffered
//! fake stream instead.

use std::os::fd::{AsRawFd, OwnedFd};

fn set_nonblock(fd: &OwnedFd) {
    let fd = fd.as_raw_fd();
    unsafe {
        let flags = libc::fcntl(fd, libc::F_GETFL);
        assert_ne!(flags, -1);
        assert_ne!(libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK), -1);
    }
}

pub fn pipe_pair(nonblock_read: bool, nonblock_write: bool) -> (OwnedFd, OwnedFd) {
    let (reader, writer) = std::io::pipe().unwrap();
    let (reader, writer) = (reader.into(), writer.into());
    if nonblock_read {
        set_nonblock(&reader);
    }
    if nonblock_write {
        set_nonblock(&writer);
    }
    (reader, writer)
}

pub fn drain(fd: &impl AsRawFd) -> Vec<u8> {
    let mut out = Vec::new();
    let mut buffer = [0u8; 16_384];
    loop {
        let count = unsafe { libc::read(fd.as_raw_fd(), buffer.as_mut_ptr().cast(), buffer.len()) };
        if count <= 0 {
            break;
        }
        out.extend_from_slice(&buffer[..count as usize]);
    }
    out
}

pub fn pattern(len: usize, seed: usize) -> Vec<u8> {
    (0..len)
        .map(|index| ((index * 7 + seed) % 251) as u8)
        .collect()
}

pub fn fill_pipe(write_fd: &impl AsRawFd) -> usize {
    // POSIX guarantees PIPE_BUF >= 512. Filling with atomic-sized writes means
    // EAGAIN proves that another portable 512-byte write would block; a larger
    // request may be rejected while implementation-specific capacity remains.
    let fill = [0xffu8; 512];
    let mut total = 0usize;
    loop {
        let count = unsafe { libc::write(write_fd.as_raw_fd(), fill.as_ptr().cast(), fill.len()) };
        if count <= 0 {
            break;
        }
        total += count as usize;
    }
    total
}

pub fn free_space(read_fd: &impl AsRawFd, len: usize) {
    let mut buffer = vec![0u8; len];
    let mut freed = 0usize;
    while freed < len {
        let count = unsafe {
            libc::read(
                read_fd.as_raw_fd(),
                buffer.as_mut_ptr().add(freed).cast(),
                len - freed,
            )
        };
        assert!(count > 0);
        freed += count as usize;
    }
}

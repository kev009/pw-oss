// sndstat registrations describe a provider's public DSP. A provider may
// keep this device registered while it reconnects to a backing output.
use std::ffi::CStr;
use std::fs::File;
use std::os::fd::AsRawFd;
use std::os::unix::fs::{FileTypeExt, MetadataExt, OpenOptionsExt};

use super::identity::DEVICE_API;
use super::sys::{NvList, NvRef};
use crate::backend::{
    ConfigurationFlags, ConversionPath, DeviceSnapshot, EndpointKey, EndpointSnapshot, RateSet,
    StreamCaps, StreamConfiguration, StreamDirection, StreamLocator,
};

pub(super) fn is_named_dsp(name: &str) -> bool {
    name.strip_prefix("dsp.").is_some_and(|suffix| {
        !suffix.is_empty()
            && suffix
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b"._-".contains(&b))
    })
}

pub(super) fn canonical_device_name(path: &str) -> Option<String> {
    device_name(&std::fs::metadata(path).ok()?)
}

fn device_name(metadata: &std::fs::Metadata) -> Option<String> {
    if !metadata.file_type().is_char_device() {
        return None;
    }
    let mut canonical = [0; libc::NAME_MAX as usize + 1];
    let ptr = unsafe {
        libc::devname_r(
            metadata.rdev(),
            libc::S_IFCHR,
            canonical.as_mut_ptr(),
            canonical.len() as i32,
        )
    };
    if ptr.is_null() {
        return None;
    }
    unsafe { CStr::from_ptr(ptr) }
        .to_str()
        .ok()
        .map(str::to_owned)
}

fn named_device(name: &str) -> Option<(File, u64)> {
    // O_PATH pins the devfs entry for identity and access checks without
    // opening a streaming descriptor or calling into the CUSE provider.
    let node = File::options()
        .read(true)
        .custom_flags(libc::O_PATH | libc::O_NOFOLLOW)
        .open(format!("/dev/{name}"))
        .ok()?;
    let metadata = node.metadata().ok()?;
    // devfs can also expose aliases for a cdev. Only the canonical name
    // may be registered, so a user entry cannot shadow a kernel PCM node.
    if device_name(&metadata)?.as_str() != name {
        return None;
    }
    Some((node, metadata.rdev()))
}

#[derive(Debug, Eq, PartialEq)]
struct DirectionInfo {
    formats: u32,
    min_channels: u32,
    max_channels: u32,
    min_rate: u32,
    max_rate: u32,
}

impl DirectionInfo {
    fn read(info: NvRef<'_>) -> Option<Self> {
        let number = |key| u32::try_from(info.number(key)?).ok();
        let formats = number(c"formats")?;
        let min_channels = number(c"min_chn")?;
        let max_channels = number(c"max_chn")?.min(libspa::sys::SPA_AUDIO_MAX_CHANNELS);
        let min_rate = number(c"min_rate")?;
        let max_rate = number(c"max_rate")?;
        if !(1..=max_channels).contains(&min_channels)
            || !(1..=max_rate).contains(&min_rate)
            || max_rate > i32::MAX as u32
            || super::backend::formats_from_native_mask(formats, true).is_empty()
        {
            return None;
        }
        Some(Self {
            formats,
            min_channels,
            max_channels,
            min_rate,
            max_rate,
        })
    }

    fn caps(&self) -> StreamCaps {
        StreamCaps {
            configurations: vec![StreamConfiguration {
                formats: super::backend::formats_from_native_mask(self.formats, true),
                channels: super::backend::channel_layouts(self.min_channels, self.max_channels),
                rates: RateSet::Range {
                    min: self.min_rate,
                    max: self.max_rate,
                },
                preferred_rate: None,
                rate_tolerance: 0,
                conversion: ConversionPath::Server,
                // sndstat does not advertise support for SET_CHNORDER.
                flags: ConfigurationFlags::with_opaque_layout(),
            }],
            preferred: 0,
        }
    }
}

#[derive(Debug, Eq, PartialEq)]
pub(super) struct UserDevice {
    pub(super) name: String,
    rdev: u64,
    playback: Option<DirectionInfo>,
    capture: Option<DirectionInfo>,
}

impl UserDevice {
    pub(super) fn from_entry(entry: NvRef<'_>) -> Option<Self> {
        if entry.boolean(c"from_user") != Some(true) {
            return None;
        }
        let name = entry.string(c"devnode")?;
        if !is_named_dsp(name) {
            return None;
        }
        let (node, rdev) = named_device(name)?;
        let direction = |count, info, mode| {
            if entry.number(count)? == 0 {
                return None;
            }
            let access = unsafe {
                libc::faccessat(
                    node.as_raw_fd(),
                    c"".as_ptr(),
                    mode,
                    libc::AT_EMPTY_PATH | libc::AT_EACCESS,
                )
            };
            if access != 0 {
                return None;
            }
            DirectionInfo::read(entry.nvlist(info)?)
        };
        let playback = direction(c"pchan", c"info_play", libc::W_OK);
        let capture = direction(c"rchan", c"info_rec", libc::R_OK);
        if playback.is_none() && capture.is_none() {
            return None;
        }
        Some(Self {
            name: name.into(),
            rdev,
            playback,
            capture,
        })
    }

    pub(super) fn lookup(name: &str) -> Option<Self> {
        Self::find(&super::devices::sndstat_snapshot()?, name)
    }

    pub(super) fn find(snapshot: &NvList, name: &str) -> Option<Self> {
        snapshot
            .root()
            .nvlist_array(c"dsps")
            .into_iter()
            .filter(|entry| entry.string(c"devnode") == Some(name))
            .find_map(Self::from_entry)
    }

    pub(super) fn caps(&self, playback: bool) -> Option<StreamCaps> {
        (if playback {
            &self.playback
        } else {
            &self.capture
        })
        .as_ref()
        .map(DirectionInfo::caps)
    }

    pub(super) fn snapshot(&self) -> DeviceSnapshot {
        let mut endpoints = Vec::new();
        for (info, direction, suffix) in [
            (&self.playback, StreamDirection::Playback, "play"),
            (&self.capture, StreamDirection::Capture, "rec"),
        ] {
            if info.is_some() {
                let name = format!("{}.{}", self.name, suffix);
                endpoints.push(EndpointSnapshot {
                    key: EndpointKey::qualified(DEVICE_API, &name),
                    object_id: u32::from(direction == StreamDirection::Capture),
                    direction,
                    name,
                    description: self.name.clone(),
                    locator: StreamLocator::new(DEVICE_API, format!("/dev/{}", self.name)),
                });
            }
        }
        DeviceSnapshot {
            description: self.name.clone(),
            endpoints,
        }
    }
}

#[cfg(test)]
impl UserDevice {
    pub(super) fn test_playback(name: &str) -> Self {
        UserDevice {
            name: name.into(),
            rdev: 42,
            playback: Some(DirectionInfo {
                formats: super::AFMT_S16_LE,
                min_channels: 2,
                max_channels: 2,
                min_rate: 48000,
                max_rate: 48000,
            }),
            capture: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::backend::RouteController as _;
    use crate::freebsd_oss::RouteController;

    #[test]
    fn only_named_dsp_basenames_are_eligible() {
        assert!(is_named_dsp("dsp.bose"));
        assert!(is_named_dsp("dsp.test_a-1.0"));
        for name in [
            "dsp",
            "dsp0",
            "dsp.",
            "dsp.a/b",
            "/dev/dsp.bose",
            "dsp.a/../mixer0",
            "mixer0",
        ] {
            assert!(!is_named_dsp(name), "{name:?}");
        }
    }

    #[test]
    fn playback_only_registration_uses_its_named_path_and_software_volume() {
        let device = UserDevice::test_playback("dsp.test");
        let snapshot = device.snapshot();
        let [endpoint] = snapshot.endpoints.as_slice() else {
            panic!("expected one endpoint")
        };
        assert_eq!(endpoint.name, "dsp.test.play");
        assert_eq!(endpoint.locator.value, "/dev/dsp.test");
        assert_eq!(endpoint.direction, StreamDirection::Playback);
        assert!(RouteController::probe(&snapshot).1.is_empty());
        assert!(device.caps(false).is_none());
        let caps = device.caps(true).unwrap();
        assert!(caps.admits(libspa::sys::SPA_AUDIO_FORMAT_S16_LE, 2, None, 48_000));
        assert!(!caps.admits(libspa::sys::SPA_AUDIO_FORMAT_S16_LE, 2, None, 44_100));
    }
}

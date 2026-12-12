use core::fmt::NumBuffer;
use nix::errno::Errno;
use std::collections::{BTreeMap, BTreeSet};
use std::ffi::{CString, c_char, c_int};

use super::abi::*;
use super::sys::{NvList, NvRef, OssFd, SysctlReader};
use super::user_device::UserDevice;
use crate::backend::{
    CatalogChange, CatalogError, CatalogGroupSnapshot, CatalogRescan, ConfigurationFlags,
    ConversionPath, DeliveryQuantum, DeviceKey, DeviceSnapshot, EndpointKey, EndpointSnapshot,
    QuantumQuality, RateSet, StreamCaps, StreamConfiguration, StreamDirection, StreamLocator,
};

// Capability discovery merges sndstat's per-direction limits with OSS engine
// details. Exclusive endpoints stay unclaimed: indexed ENGINEINFO requests go
// through their mixer control descriptor. Shareable endpoints additionally
// use a transient DSP open for empirical SETCHANNELS/SPEED probes; OSS grants
// the nearest supported value, and the caller falls back if that open is busy.

// native per-direction device info from the sndstat(4) nvlist interface -
// no dsp open, so an exclusive device's only channel stays unclaimed
pub(crate) struct SndstatDspInfo {
    pub formats: u32,
    pub min_rate: u32,
    pub max_rate: u32,
    pub min_chn: u32,
    pub max_chn: u32,
    pub exclusive: Option<bool>, // vchans off for this direction; None = can't tell
    pub vchan_rate: u32,         // the parent's mix rate while vchans are on
    pub bitperfect: bool,
}

// one packed snapshot of every sound device from sndstat(4)
pub(super) fn sndstat_snapshot() -> Option<NvList> {
    let fd = OssFd::open(c"/dev/sndstat", libc::O_RDONLY).ok()?;
    NvList::unpack(&sndstat_snapshot_bytes(fd.raw())?)
}

// pcm unit numbers plus per-direction channel presence; user-registered
// devices (virtual_oss) are excluded explicitly instead of by name prefix
fn sndstat_pcm_devices(nvl: &NvList) -> Vec<(u32, bool, bool)> {
    let mut out = vec![];
    for dev in nvl.root().nvlist_array(c"dsps") {
        if dev.boolean(c"from_user").unwrap_or(false) {
            continue;
        }
        let Some(unit) = dev
            .string(c"nameunit")
            .and_then(|nu| nu.strip_prefix("pcm"))
            .and_then(|u| u.parse::<u32>().ok())
        else {
            continue;
        };
        out.push((
            unit,
            dev.number(c"pchan").unwrap_or(0) > 0,
            dev.number(c"rchan").unwrap_or(0) > 0,
        ));
    }
    out
}

#[cfg(test)]
pub(super) fn snd_dummy_unit() -> Option<u32> {
    let mut sysctl = SysctlReader::new();
    sndstat_pcm_devices(&sndstat_snapshot()?)
        .into_iter()
        .map(|(unit, _, _)| unit)
        .find(|unit| {
            sysctl
                .read_string(format!("dev.pcm.{unit}.%desc"), 1024)
                .is_ok_and(|description| description == "Dummy Audio Device")
        })
}

pub(crate) fn sndstat_dsp_info(devnode: &str, play: bool) -> Option<SndstatDspInfo> {
    kernel_dsp_info(&sndstat_snapshot()?, devnode, play)
}

fn kernel_dsp_info(nvl: &NvList, devnode: &str, play: bool) -> Option<SndstatDspInfo> {
    let root = nvl.root();
    for dev in root.nvlist_array(c"dsps") {
        // a user-registered device (virtual_oss) may carry any devnode string;
        // don't let it shadow a kernel one
        if dev.boolean(c"from_user").unwrap_or(false) || dev.string(c"devnode") != Some(devnode) {
            continue;
        }
        // absent for a direction with no channels
        let info = dev.nvlist(if play { c"info_play" } else { c"info_rec" })?;
        let num = |r: NvRef, k: &std::ffi::CStr| r.number(k).unwrap_or(0) as u32;

        let (mut exclusive, mut vchan_rate, mut bitperfect) = (None, 0, false);
        if let Some(p) = dev.nvlist(c"provider_info") {
            // FreeBSD 14.5 and later report whether vchans are enabled.
            // Older numeric entries count live vchans and can be zero even
            // when enabled, so only a positive count is conclusive.
            let key = if play { c"pvchan" } else { c"rvchan" };
            exclusive = match (p.boolean(key), p.number(key)) {
                (Some(enabled), _) => Some(!enabled),
                (None, Some(n)) if n > 0 => Some(false),
                _ => None,
            };
            vchan_rate = num(p, if play { c"pvchanrate" } else { c"rvchanrate" });
            bitperfect = p.boolean(c"bitperfect").unwrap_or(false);
        }

        return Some(SndstatDspInfo {
            formats: num(info, c"formats"),
            min_rate: num(info, c"min_rate"),
            max_rate: num(info, c"max_rate"),
            min_chn: num(info, c"min_chn"),
            max_chn: num(info, c"max_chn"),
            exclusive,
            vchan_rate,
            bitperfect,
        });
    }
    None
}

fn caps_from_sndstat(nv: &SndstatDspInfo, rates: Vec<u32>) -> StreamCaps {
    StreamCaps {
        configurations: vec![StreamConfiguration {
            formats: super::backend::formats_from_native_mask(nv.formats, nv.bitperfect),
            channels: super::backend::channel_layouts(
                nv.min_chn.max(1),
                nv.max_chn.max(nv.min_chn).max(1),
            ),
            rates: if rates.is_empty() {
                RateSet::Range {
                    min: nv.min_rate.max(1),
                    max: nv.max_rate.max(nv.min_rate).max(1),
                }
            } else {
                RateSet::Discrete(rates)
            },
            preferred_rate: None, // the native values are the preference
            rate_tolerance: feeder_rate_round(),
            conversion: if nv.bitperfect {
                ConversionPath::None
            } else {
                ConversionPath::Kernel
            },
            flags: if nv.bitperfect {
                ConfigurationFlags::with_opaque_layout()
            } else {
                ConfigurationFlags::with_layout_reorder_and_opaque()
            },
        }],
        preferred: 0,
    }
}

fn mixer_control_path(path: &str) -> Option<(CString, u32)> {
    let unit = path
        .trim_start_matches("/dev/")
        .strip_prefix("dsp")?
        .parse::<u32>()
        .ok()?;
    Some((CString::new(format!("/dev/mixer{unit}")).ok()?, unit))
}

#[derive(Clone, Debug, Eq, PartialEq)]
struct BusyOwner {
    pid: Option<c_int>,
    command: Option<String>,
}

fn c_char_text(value: &[c_char]) -> Option<String> {
    let end = value
        .iter()
        .position(|byte| *byte == 0)
        .unwrap_or(value.len());
    let bytes = value[..end]
        .iter()
        .map(|byte| *byte as u8)
        .collect::<Vec<_>>();
    let text = String::from_utf8_lossy(&bytes).trim().to_string();
    (!text.is_empty()).then_some(text)
}

fn select_busy_owner(
    unit: u32,
    play: bool,
    infos: impl IntoIterator<Item = oss_audioinfo>,
) -> Option<BusyOwner> {
    let direction_cap = if play { PCM_CAP_OUTPUT } else { PCM_CAP_INPUT };
    let open_mode = if play {
        PCM_ENABLE_OUTPUT
    } else {
        PCM_ENABLE_INPUT
    };
    // A busy primary channel hosting vchans may precede the process-owned
    // virtual channel and still carry the kernel's "<UNUSED>" identity.
    // Prefer an attributed engine, while retaining an unattributed match so
    // the diagnostic can still distinguish a busy channel from no match.
    // ENGINEINFO cannot prove which allocation blocked the failed open, so
    // even the preferred identity remains diagnostic context only.
    let mut best: Option<BusyOwner> = None;
    for info in infos.into_iter().filter(|info| {
        info.card_number == unit as c_int
            && info.caps & direction_cap != 0
            && info.busy & open_mode != 0
    }) {
        let owner = BusyOwner {
            pid: (info.pid > 0).then_some(info.pid),
            command: c_char_text(&info.cmd).filter(|command| command != "<UNUSED>"),
        };
        if owner.pid.is_some() {
            return Some(owner);
        }
        if best
            .as_ref()
            .is_none_or(|current| current.command.is_none() && owner.command.is_some())
        {
            best = Some(owner);
        }
    }
    best
}

fn busy_owner(path: &str, play: bool) -> Option<BusyOwner> {
    let (control_path, unit) = mixer_control_path(path)?;
    let fd = OssFd::open(&control_path, libc::O_RDONLY | libc::O_NONBLOCK).ok()?;
    let infos = (0..4096).map_while(|device| engine_info_at(fd.raw(), device));
    select_busy_owner(unit, play, infos)
}

pub(super) fn open_failure_diagnostic(path: &str, play: bool, error: Errno) -> Option<String> {
    let direction = if play { "playback" } else { "capture" };
    match error {
        Errno::EACCES | Errno::EPERM => Some(format!(
            "{path}: {direction} access denied; check devfs permissions and ACLs for the PipeWire service user"
        )),
        Errno::EBUSY => {
            let detail = match busy_owner(path, play) {
                Some(BusyOwner {
                    pid: Some(pid),
                    command: Some(command),
                }) => format!("held by {command}, pid {pid}"),
                Some(BusyOwner {
                    pid: Some(pid),
                    command: None,
                }) => format!("held by pid {pid}"),
                Some(BusyOwner {
                    pid: None,
                    command: Some(command),
                }) => format!("held by {command}"),
                Some(BusyOwner {
                    pid: None,
                    command: None,
                })
                | None => "owner unavailable".to_string(),
            };
            Some(format!("{path}: {direction} channel is busy ({detail})"))
        }
        _ => None,
    }
}

fn collect_native_rates(
    unit: u32,
    play: bool,
    infos: impl IntoIterator<Item = oss_audioinfo>,
) -> Vec<u32> {
    let direction = if play { PCM_CAP_OUTPUT } else { PCM_CAP_INPUT };
    let mut rates = vec![];
    for ai in infos {
        if ai.card_number != unit as c_int
            || ai.caps & direction == 0
            || ai.caps & PCM_CAP_VIRTUAL != 0
        {
            continue;
        }
        for i in 0..ai.nrates.min(20) as usize {
            rates.push(ai.rates[i]);
        }
    }
    rates.retain(|r| *r > 0);
    rates.sort_unstable();
    rates.dedup();
    rates
}

// The native rate set of an exclusive device. Query indexed ENGINEINFO
// records through the mixer control descriptor: unlike opening /dev/dspN,
// this never claims the device's only PCM channel. Bitperfect rates are not a
// dense range; admitting an arbitrary in-range playback rate can pitch-shift
// while SNDCTL_DSP_SPEED still echoes the requested value.
fn native_rates(path: &str, play: bool) -> Vec<u32> {
    let Some((control_path, unit)) = mixer_control_path(path) else {
        return vec![];
    };
    let Ok(fd) = OssFd::open(&control_path, libc::O_RDONLY | libc::O_NONBLOCK) else {
        return vec![];
    };
    let infos = (0..4096).map_while(|device| engine_info_at(fd.raw(), device));
    collect_native_rates(unit, play, infos)
}

fn exclusive_rate_fallback(nv: &SndstatDspInfo, mut rates: Vec<u32>) -> Vec<u32> {
    if rates.is_empty() {
        let min = nv.min_rate.max(1);
        let max = nv.max_rate.max(nv.min_rate).max(1);
        rates.push(min);
        if max != min {
            rates.push(max);
        }
    }
    rates
}

pub(crate) fn probe_caps(path: &str, play: bool) -> Option<StreamCaps> {
    if let Some(name) = path.strip_prefix("/dev/")
        && super::user_device::is_named_dsp(name)
    {
        return probe_named_caps(path, play, &sndstat_snapshot()?);
    }
    let native = sndstat_dsp_info(path.trim_start_matches("/dev/"), play);
    probe_pcm_caps(path, play, native)
}

pub(super) fn probe_named_caps(path: &str, play: bool, snapshot: &NvList) -> Option<StreamCaps> {
    let name = super::user_device::canonical_device_name(path)?;
    if super::user_device::is_named_dsp(&name) {
        // A CUSE provider may stall even a nonblocking stream open. Wait for
        // usable registration metadata, including when the cdev already exists.
        return UserDevice::find(snapshot, &name)?.caps(play);
    }
    // devfs also provides dotted aliases for kernel PCM, such as dsp.dummy.
    let native = kernel_dsp_info(snapshot, &name, play)?;
    probe_pcm_caps(&format!("/dev/{name}"), play, Some(native))
}

fn probed_limit(grant: Option<c_int>, fallback: Option<u32>) -> Option<u32> {
    grant
        .and_then(|value| u32::try_from(value).ok())
        .filter(|&value| value > 0)
        .or_else(|| fallback.filter(|&value| value > 0))
}

fn probe_pcm_caps(path: &str, play: bool, native: Option<SndstatDspInfo>) -> Option<StreamCaps> {
    // An exclusive channel (bitperfect or vchans off) negotiates the native
    // values verbatim. Build its limits from sndstat and obtain any discrete
    // rate list through a non-PCM control descriptor.
    if let Some(nv) = &native
        && (nv.bitperfect || nv.exclusive == Some(true))
    {
        // If indexed ENGINEINFO is unavailable, use the native extrema for
        // every exclusive endpoint. They are incomplete but safe, whereas a
        // dense range would admit pitch-shifting non-native rates.
        let rates = exclusive_rate_fallback(nv, native_rates(path, play));
        return Some(caps_from_sndstat(nv, rates));
    }

    let cpath = CString::new(path).ok()?;
    let mode = if play { libc::O_WRONLY } else { libc::O_RDONLY };
    let Ok(fd) = OssFd::open(&cpath, mode | libc::O_NONBLOCK) else {
        // busy or transiently gone: the native info still beats the caller's
        // conservative stereo fallback
        return native.as_ref().map(|nv| caps_from_sndstat(nv, vec![]));
    };
    let raw_fd = fd.raw();

    // All grants come from this direction's open. ENGINEINFO(-1) can
    // describe another open on the same cdev, including the other direction.
    let nv = native.as_ref();
    let formats = supported_formats(raw_fd)
        .map(|mask| mask as u32)
        .filter(|&mask| mask != 0)
        .or_else(|| nv.map(|info| info.formats).filter(|&mask| mask != 0))?;
    let min_channels = probed_limit(probe_min_channels(raw_fd), nv.map(|info| info.min_chn))?;
    let max_channels = probed_limit(probe_max_channels(raw_fd), nv.map(|info| info.max_chn))?;
    let min_rate = probed_limit(probe_rate(raw_fd, 8_000), nv.map(|info| info.min_rate))?;
    let max_rate = probed_limit(probe_rate(raw_fd, 192_000), nv.map(|info| info.max_rate))?;
    if max_channels < min_channels || max_rate < min_rate {
        return None;
    }

    // On a vchan the parent hardware mixes at its vchanrate (from the sndstat
    // nvlist); preferring it avoids a second in-kernel resample on non-48k
    // parents. Zero/absent (direct channel) just means no preference.
    let preferred_rate = nv
        .map(|nv| nv.vchan_rate)
        .filter(|r| *r != 0 && (min_rate..=max_rate).contains(r));

    Some(StreamCaps {
        configurations: vec![StreamConfiguration {
            formats: super::backend::formats_from_native_mask(formats, false),
            channels: super::backend::channel_layouts(min_channels, max_channels),
            rates: RateSet::Range {
                min: min_rate,
                max: max_rate,
            },
            preferred_rate,
            rate_tolerance: feeder_rate_round(),
            conversion: ConversionPath::Kernel,
            flags: ConfigurationFlags::with_layout_reorder_and_opaque(),
        }],
        preferred: 0,
    })
}
// The device's real drain quantum, as TIME: the hardware buffer blocksize of
// the primary (non-virtual) channel for the direction, from the sndstat
// channel info. The soft fragsize GETOSPACE reports can understate it badly
// on drivers that ignore SETFRAGMENT and pull fixed transfers (uaudio:
// buffer_ms of audio per completion) - and for vchan children the parent's
// hardware cadence governs the mix pull the same way. Time-domain so a later
// rate renegotiation converts cleanly; drivers with rate-proportional blocks
// (fixed frame counts) read slightly large or small across rates, which only
// shifts a floor. Unavailable means to use the soft fragment size alone.
pub(crate) fn delivery_quantum(devnode: &str, play: bool) -> DeliveryQuantum {
    let devnode = devnode.trim_start_matches("/dev/"); // sndstat devnodes are bare
    let want_dir = if play {
        PCM_CAP_OUTPUT as u64
    } else {
        PCM_CAP_INPUT as u64
    };
    let mut quantum = DeliveryQuantum::unavailable();
    let Some(nvl) = sndstat_snapshot() else {
        return quantum;
    };
    for dev in nvl.root().nvlist_array(c"dsps") {
        if dev.boolean(c"from_user").unwrap_or(false) || dev.string(c"devnode") != Some(devnode) {
            continue;
        }
        let Some(p) = dev.nvlist(c"provider_info") else {
            return quantum;
        };
        for chan in p.nvlist_array(c"channel_info") {
            let caps = chan.number(c"caps").unwrap_or(0);
            if caps & PCM_CAP_VIRTUAL as u64 != 0 || caps & want_dir == 0 {
                continue;
            }
            let blksz = chan.number(c"hwbuf_blksz").unwrap_or(0);
            let rate = chan.number(c"hwbuf_rate").unwrap_or(0);
            let stride = afmt_frame_bytes(chan.number(c"hwbuf_format").unwrap_or(0) as u32) as u64;
            if blksz > 0 && rate > 0 && stride > 0 {
                let candidate = DeliveryQuantum {
                    frames: (blksz / stride).min(u64::from(u32::MAX)) as u32,
                    rate: rate.min(u64::from(u32::MAX)) as u32,
                    quality: QuantumQuality::Estimated,
                };
                if candidate.duration_ns() > quantum.duration_ns() {
                    quantum = candidate;
                }
            }
        }
        break;
    }
    quantum
}
#[derive(Debug)]
struct PcmDevice {
    index: u32,
    desc: String,
    location: String,
    play: bool,
    rec: bool,
}

// usb_devinfo() omits the class field for vendor-specific devices.
fn usb_product_name(desc: &str) -> Option<&str> {
    let (prefix, address) = desc.rsplit_once(", addr ")?;
    let (name, revisions) = prefix.rsplit_once(", rev ")?;
    let (usb, device) = revisions.split_once('/')?;
    let valid_revision = |rev: &str| {
        rev.split_once('.').is_some_and(|(major, minor)| {
            !major.is_empty()
                && major.bytes().all(|b| b.is_ascii_hexdigit())
                && minor.len() == 2
                && minor.bytes().all(|b| b.is_ascii_hexdigit())
        })
    };
    let decimal = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    if !decimal(address) || !valid_revision(usb) || !valid_revision(device) {
        return None;
    }
    if let Some((product, class)) = name.rsplit_once(", class ")
        && let Some((class, subclass)) = class.split_once('/')
        && decimal(class)
        && decimal(subclass)
    {
        return Some(product);
    }
    Some(name)
}

pub(crate) fn read_pcm_device_description(sysctl: &mut SysctlReader, index: u32) -> Option<String> {
    let parent = sysctl
        .read_string(format!("dev.pcm.{index}.%parent"), 1024)
        .ok()?; // the device can detach mid-enumeration
    if let Some(unit_str) = parent.strip_prefix("uaudio")
        && let Ok(unit) = unit_str.parse::<u32>()
        && let Ok(desc) = sysctl.read_string(format!("dev.uaudio.{unit}.%desc"), 1024)
    {
        return Some(usb_product_name(&desc).unwrap_or(&desc).to_owned());
    }

    sysctl
        .read_string(format!("dev.pcm.{index}.%desc"), 1024)
        .ok()
}

fn group_pcm_devices_by_parent(indexes: &[u32]) -> BTreeMap<String, Vec<u32>> {
    let mut sysctl = SysctlReader::new();
    let mut indexes_by_parent: BTreeMap<String, Vec<u32>> = BTreeMap::new();
    for index in indexes {
        if let Ok(parent) = sysctl.read_string(format!("dev.pcm.{index}.%parent"), 1024) {
            let values = indexes_by_parent.entry(parent).or_default();
            values.push(*index);
        }
    }
    indexes_by_parent
}

#[derive(Debug, Eq, PartialEq)]
enum DeviceGroup {
    Pcm(Vec<u32>),
    User { id: u32, device: UserDevice },
}

impl DeviceGroup {
    fn object_id(&self) -> u32 {
        match self {
            Self::Pcm(units) => units[0],
            Self::User { id, .. } => *id,
        }
    }

    fn diagnostic(&self, key: &str) -> String {
        match self {
            Self::Pcm(units) => format!("{key} ({units:?})"),
            Self::User { .. } => key.into(),
        }
    }

    fn snapshot(&self, key: &str) -> CatalogGroupSnapshot {
        match self {
            Self::Pcm(units) => {
                group_snapshot(key, units).expect("PCM groups contain at least one unit")
            }
            Self::User { id, device } => CatalogGroupSnapshot {
                object_id: *id,
                key: DeviceKey::qualified(super::identity::DEVICE_API, key),
                properties: vec![
                    (super::identity::PARENT_DEVICE.into(), key.into()),
                    (super::identity::USER_DEVICE.into(), device.name.clone()),
                ],
            },
        }
    }
}

type Groups = BTreeMap<String, DeviceGroup>;

fn read_device_groups(previous: &Groups) -> Result<Groups, Errno> {
    let nvl = sndstat_snapshot().ok_or(Errno::ENXIO)?;
    let units = sndstat_pcm_devices(&nvl)
        .into_iter()
        .map(|(unit, _, _)| unit)
        .collect::<Vec<_>>();
    let groups = group_pcm_devices_by_parent(&units)
        .into_iter()
        .map(|(key, units)| (key, DeviceGroup::Pcm(units)))
        .collect();
    let mut users = BTreeMap::new();
    for device in nvl
        .root()
        .nvlist_array(c"dsps")
        .into_iter()
        .filter_map(UserDevice::from_entry)
    {
        users.entry(device.name.clone()).or_insert(device);
    }
    Ok(with_user_groups(groups, users, previous))
}

fn with_user_groups(
    mut groups: Groups,
    users: BTreeMap<String, UserDevice>,
    previous: &Groups,
) -> Groups {
    // Keep existing SPA ids across scans. If a new PCM group needs a user's
    // id, move just that user. WirePlumber indexes managed objects by id.
    let mut used: BTreeSet<u32> = groups.values().map(DeviceGroup::object_id).collect();
    let mut pending = Vec::new();
    for (key, device) in users {
        if groups.contains_key(&key) {
            continue;
        }
        if let Some(DeviceGroup::User { id, .. }) = previous.get(&key)
            && used.insert(*id)
        {
            groups.insert(key, DeviceGroup::User { id: *id, device });
        } else {
            pending.push((key, device));
        }
    }
    let mut free = (0..u32::MAX).filter(|id| !used.contains(id));
    for ((key, device), id) in pending.into_iter().zip(&mut free) {
        groups.insert(key, DeviceGroup::User { id, device });
    }
    groups
}

fn list_audio_devices(indexes: &[u32]) -> Vec<PcmDevice> {
    let mut result = Vec::with_capacity(indexes.len());
    let mut sysctl = SysctlReader::new();
    // Direction support from the nvlist channel counts (vchans on or off);
    // dev.pcm.N.mode (1 = mixer, 2 = play, 4 = rec) only covers a transient
    // nvlist failure.
    let chans = sndstat_snapshot().as_ref().map(sndstat_pcm_devices);

    for index in indexes {
        if let Some(desc) = read_pcm_device_description(&mut sysctl, *index)
            && let Ok(location) = sysctl.read_string(format!("dev.pcm.{index}.%location"), 1024)
        {
            let from_nv = chans.as_ref().and_then(|c| {
                c.iter()
                    .find(|(unit, _, _)| unit == index)
                    .map(|&(_, play, rec)| (play, rec))
            });
            let (play, rec) = match from_nv {
                Some(dirs) => dirs,
                None => match super::sys::read_sysctl_u32(format!("dev.pcm.{index}.mode")) {
                    Ok(mode) => (mode & 2 != 0, mode & 4 != 0),
                    Err(_) => (false, false),
                },
            };
            result.push(PcmDevice {
                index: *index,
                desc,
                location,
                play,
                rec,
            });
        }
    }

    result
}

fn common_description(devices: &[PcmDevice]) -> String {
    // A sndstat group represents several PCM endpoints as one SPA device, so
    // name it with their longest common description prefix. Drivers commonly
    // append endpoint details in parentheses; trimming a dangling " (" keeps
    // the shared group label readable when that suffix is where they diverge.
    let mut description = devices[0].desc.clone();
    for device in &devices[1..] {
        let count = description
            .chars()
            .zip(device.desc.chars())
            .take_while(|(a, b)| a == b)
            .map(|(c, _)| c.len_utf8())
            .sum();
        description.truncate(count);
    }
    while description.ends_with(' ') || description.ends_with('(') {
        description.truncate(description.len() - 1);
    }
    description
}

pub(crate) fn device_snapshot(indexes: &[u32]) -> Option<DeviceSnapshot> {
    let devices = list_audio_devices(indexes);
    if devices.is_empty() {
        return None;
    }
    let description = common_description(&devices);
    let mut endpoints = Vec::new();
    for device in devices {
        let endpoint_description = if device.desc == description && !device.location.is_empty() {
            format!("{} @ {}", device.desc, device.location)
        } else {
            device.desc
        };
        for (direction, enabled, suffix) in [
            (StreamDirection::Playback, device.play, "play"),
            (StreamDirection::Capture, device.rec, "rec"),
        ] {
            if enabled {
                let name = format!("pcm{}.{}", device.index, suffix);
                endpoints.push(EndpointSnapshot {
                    key: EndpointKey::qualified(super::identity::DEVICE_API, &name),
                    object_id: device.index * 2 + u32::from(direction == StreamDirection::Capture),
                    direction,
                    name,
                    description: endpoint_description.clone(),
                    locator: StreamLocator::new(
                        super::identity::DEVICE_API,
                        super::identity::stream_path(device.index),
                    ),
                });
            }
        }
    }
    Some(DeviceSnapshot {
        description,
        endpoints,
    })
}

fn group_snapshot(key: &str, indexes: &[u32]) -> Option<CatalogGroupSnapshot> {
    let (&object_id, remaining) = indexes.split_first()?;
    let mut buffer = NumBuffer::new();
    let mut indexes_value = object_id.format_into(&mut buffer).to_owned();
    for index in remaining {
        indexes_value.push(',');
        indexes_value.push_str(index.format_into(&mut buffer));
    }
    Some(CatalogGroupSnapshot {
        properties: vec![
            (super::identity::PARENT_DEVICE.to_string(), key.to_owned()),
            (super::identity::DEVICE_INDEXES.to_string(), indexes_value),
        ],
        key: DeviceKey::qualified(super::identity::DEVICE_API, key),
        object_id,
    })
}

pub(crate) struct DeviceCatalog {
    groups: Groups,
}

impl DeviceCatalog {
    pub(crate) const fn open_error_context() -> &'static str {
        "Can't open /dev/sndstat"
    }

    pub(crate) const fn refresh_error_context() -> &'static str {
        "can't re-read sndstat"
    }

    pub(crate) fn scan() -> Result<Self, CatalogError> {
        read_device_groups(&Groups::new())
            .map(|groups| Self { groups })
            .map_err(|error| CatalogError::new(error as i32, error.desc()))
    }

    pub(crate) fn snapshots(&self) -> Vec<CatalogGroupSnapshot> {
        self.groups
            .iter()
            .map(|(key, group)| group.snapshot(key))
            .collect()
    }

    pub(super) fn has_user_device(&self, name: &str) -> bool {
        matches!(self.groups.get(name), Some(DeviceGroup::User { .. }))
    }

    pub(super) fn rescan(&mut self, detached: &[String]) -> CatalogRescan {
        self.rescan_with(detached, read_device_groups)
    }

    fn rescan_with(
        &mut self,
        detached: &[String],
        read: impl FnOnce(&Groups) -> Result<Groups, Errno>,
    ) -> CatalogRescan {
        let mut changes = Vec::new();
        // Force-retract a named group before reading sndstat. A fast replug can
        // deliver the '-' event after a replacement has attached with the same
        // nameunit and index set; a plain old/new map diff would then look
        // unchanged and leave nodes bound to the retired hardware instance.
        for subject in detached {
            let key = if let Some(unit) = subject
                .strip_prefix("pcm")
                .and_then(|unit| unit.parse::<u32>().ok())
            {
                self.groups
                    .iter()
                    .find(|(_, group)| matches!(group, DeviceGroup::Pcm(units) if units.contains(&unit)))
                    .map(|(key, _)| key.clone())
            } else if self.groups.contains_key(subject) {
                Some(subject.clone())
            } else {
                None
            };
            if let Some(key) = key
                && let Some(group) = self.groups.remove(&key)
            {
                changes.push(CatalogChange::Removed {
                    object_id: group.object_id(),
                    diagnostic: format!("{} on detach", group.diagnostic(&key)),
                });
            }
        }

        let new_groups = match read(&self.groups) {
            Ok(groups) => groups,
            Err(error) => {
                return CatalogRescan {
                    changes,
                    error: Some(CatalogError::new(error as i32, error.desc())),
                };
            }
        };
        let old_groups = std::mem::replace(&mut self.groups, new_groups);
        for (key, group) in &old_groups {
            if self.groups.get(key) != Some(group) {
                changes.push(CatalogChange::Removed {
                    object_id: group.object_id(),
                    diagnostic: group.diagnostic(key),
                });
            }
        }
        for (key, group) in &self.groups {
            if old_groups.get(key) != Some(group) {
                changes.push(CatalogChange::Added {
                    snapshot: group.snapshot(key),
                    diagnostic: group.diagnostic(key),
                });
            }
        }
        CatalogRescan {
            changes,
            error: None,
        }
    }
}

impl crate::backend::DeviceCatalog for DeviceCatalog {
    fn open_error_context() -> &'static str {
        Self::open_error_context()
    }

    fn refresh_error_context() -> &'static str {
        Self::refresh_error_context()
    }

    fn scan() -> Result<Self, CatalogError> {
        Self::scan()
    }

    fn snapshots(&self) -> Vec<CatalogGroupSnapshot> {
        self.snapshots()
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;
    use std::ffi::c_char;

    use nix::errno::Errno;

    use super::{
        BusyOwner, DeviceCatalog, PcmDevice, SndstatDspInfo, collect_native_rates,
        common_description, exclusive_rate_fallback, mixer_control_path, open_failure_diagnostic,
        select_busy_owner,
    };
    use crate::freebsd_oss::abi::{
        PCM_CAP_INPUT, PCM_CAP_OUTPUT, PCM_CAP_VIRTUAL, PCM_ENABLE_INPUT, PCM_ENABLE_OUTPUT,
        oss_audioinfo,
    };

    fn pcm(desc: &str) -> PcmDevice {
        PcmDevice {
            index: 0,
            desc: desc.to_string(),
            location: String::new(),
            play: true,
            rec: false,
        }
    }

    fn engine(unit: i32, caps: i32, rates: &[u32]) -> oss_audioinfo {
        let mut info = unsafe { std::mem::zeroed::<oss_audioinfo>() };
        info.card_number = unit;
        info.caps = caps;
        info.nrates = rates.len() as u32;
        info.rates[..rates.len()].copy_from_slice(rates);
        info
    }

    fn busy_engine(unit: i32, caps: i32, busy: i32, pid: i32, command: &[u8]) -> oss_audioinfo {
        let mut info = engine(unit, caps, &[]);
        info.busy = busy;
        info.pid = pid;
        for (slot, byte) in info.cmd.iter_mut().zip(command.iter().copied()) {
            *slot = byte as c_char;
        }
        info
    }

    #[test]
    fn busy_owner_matches_pcm_unit_direction_and_open_state() {
        let infos = [
            busy_engine(3, PCM_CAP_OUTPUT, PCM_ENABLE_OUTPUT, 10, b"wrong-unit"),
            busy_engine(2, PCM_CAP_INPUT, PCM_ENABLE_INPUT, 11, b"capture"),
            busy_engine(2, PCM_CAP_OUTPUT, 0, 12, b"idle"),
            busy_engine(2, PCM_CAP_OUTPUT, PCM_ENABLE_OUTPUT, 13, b"music\0ignored"),
        ];
        assert_eq!(
            select_busy_owner(2, true, infos),
            Some(BusyOwner {
                pid: Some(13),
                command: Some("music".into()),
            })
        );
        assert_eq!(
            select_busy_owner(2, false, infos),
            Some(BusyOwner {
                pid: Some(11),
                command: Some("capture".into()),
            })
        );
    }

    #[test]
    fn busy_owner_prefers_attributed_vchan_over_unattributed_primary() {
        let infos = [
            busy_engine(2, PCM_CAP_OUTPUT, PCM_ENABLE_OUTPUT, -1, b"<UNUSED>"),
            busy_engine(
                2,
                PCM_CAP_OUTPUT | PCM_CAP_VIRTUAL,
                PCM_ENABLE_OUTPUT,
                42,
                b"pipewire",
            ),
        ];
        assert_eq!(
            select_busy_owner(2, true, infos),
            Some(BusyOwner {
                pid: Some(42),
                command: Some("pipewire".into()),
            })
        );
    }

    #[test]
    fn busy_owner_retains_an_unattributed_busy_engine() {
        assert_eq!(
            select_busy_owner(
                2,
                true,
                [busy_engine(
                    2,
                    PCM_CAP_OUTPUT,
                    PCM_ENABLE_OUTPUT,
                    -1,
                    b"<UNUSED>",
                )],
            ),
            Some(BusyOwner {
                pid: None,
                command: None,
            })
        );
    }

    #[test]
    fn open_failure_diagnostic_is_limited_to_access_and_busy_errors() {
        assert_eq!(
            open_failure_diagnostic("/dev/dsp2", true, Errno::EACCES),
            Some(
                "/dev/dsp2: playback access denied; check devfs permissions and ACLs for the PipeWire service user"
                    .into()
            )
        );
        assert!(
            open_failure_diagnostic("/dev/dsp.invalid", false, Errno::EBUSY)
                .is_some_and(|message| message.ends_with("(owner unavailable)"))
        );
        assert_eq!(
            open_failure_diagnostic("/dev/dsp2", true, Errno::ENODEV),
            None
        );
    }

    #[test]
    fn unterminated_engine_command_is_bounded_by_its_abi_field() {
        let info = busy_engine(2, PCM_CAP_OUTPUT, PCM_ENABLE_OUTPUT, 13, &[b'x'; 64]);
        assert_eq!(
            select_busy_owner(2, true, [info])
                .and_then(|owner| owner.command)
                .as_deref(),
            Some("xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx")
        );
    }

    #[test]
    fn a_successful_probe_is_never_widened_by_native_limits() {
        assert_eq!(super::probed_limit(Some(8), Some(16)), Some(8));
        for missing in [None, Some(0), Some(-1)] {
            assert_eq!(super::probed_limit(missing, Some(16)), Some(16));
            assert_eq!(super::probed_limit(missing, Some(0)), None);
            assert_eq!(super::probed_limit(missing, None), None);
        }
    }

    #[test]
    fn exclusive_rates_use_matching_direct_control_engines() {
        let infos = [
            engine(3, PCM_CAP_OUTPUT, &[96_000, 48_000]),
            engine(3, PCM_CAP_OUTPUT | PCM_CAP_VIRTUAL, &[44_100]),
            engine(3, PCM_CAP_INPUT, &[32_000]),
            engine(4, PCM_CAP_OUTPUT, &[192_000]),
            engine(3, PCM_CAP_OUTPUT, &[48_000, 192_000]),
        ];
        assert_eq!(
            collect_native_rates(3, true, infos),
            [48_000, 96_000, 192_000]
        );
    }

    #[test]
    fn exclusive_rate_probe_uses_the_pcm_units_mixer() {
        let (path, unit) = mixer_control_path("/dev/dsp12").unwrap();
        assert_eq!(path.to_str().unwrap(), "/dev/mixer12");
        assert_eq!(unit, 12);
        assert!(mixer_control_path("/dev/dsp").is_none());
        assert!(mixer_control_path("/dev/audio12").is_none());
    }

    #[test]
    fn every_exclusive_endpoint_falls_back_to_discrete_rate_extrema() {
        let info = SndstatDspInfo {
            formats: 0,
            min_rate: 44_100,
            max_rate: 192_000,
            min_chn: 1,
            max_chn: 2,
            exclusive: Some(true),
            vchan_rate: 0,
            bitperfect: false,
        };
        assert_eq!(exclusive_rate_fallback(&info, vec![]), [44_100, 192_000]);
        assert_eq!(exclusive_rate_fallback(&info, vec![96_000]), [96_000]);
    }

    #[test]
    fn usb_description_keeps_the_product_and_trims_kernel_fields() {
        for addr in [1, 12, 127] {
            for class in ["", ", class 0/16"] {
                let desc = format!("Acme, class compliant DAC{class}, rev 2.00/a.1f, addr {addr}");
                assert_eq!(
                    super::usb_product_name(&desc),
                    Some("Acme, class compliant DAC")
                );
            }
        }
        for desc in [
            "Acme DAC",
            "Acme, rev 2.00/1.00, addr ",
            "Acme, rev special, addr 12",
            "Acme, rev 2.00/1.00, addr 12x",
        ] {
            assert_eq!(super::usb_product_name(desc), None);
        }
    }

    #[test]
    fn common_description_stops_at_a_utf8_character_boundary() {
        assert_eq!(
            common_description(&[pcm("Beyoncé DAC"), pcm("Beyoncê ADC")]),
            "Beyonc"
        );
    }

    #[test]
    fn pcm_format_widths_cover_every_supported_storage_width() {
        const STEREO: u32 = 2 << 20;

        assert_eq!(super::afmt_frame_bytes(super::AFMT_MU_LAW), 1);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_A_LAW | STEREO), 2);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_U8), 1);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_U8 | STEREO), 2);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_S8 | STEREO), 2);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_U16_LE), 2);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_U16_BE | STEREO), 4);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_S24_LE), 3);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_S24_BE | STEREO), 6);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_U24_LE), 3);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_U24_BE | STEREO), 6);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_U32_LE), 4);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_U32_BE | STEREO), 8);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_F32_LE), 4);
        assert_eq!(super::afmt_frame_bytes(super::AFMT_F32_BE | STEREO), 8);
    }

    #[test]
    fn group_snapshot_serializes_pcm_indexes_in_order() {
        assert!(super::group_snapshot("usb-dac", &[]).is_none());
        for (indexes, expected) in [(&[0][..], "0"), (&[12, 0, u32::MAX][..], "12,0,4294967295")] {
            let snapshot = super::group_snapshot("usb-dac", indexes).unwrap();
            assert_eq!(snapshot.object_id, indexes[0]);
            assert!(snapshot.properties.iter().any(|(key, value)| {
                key == crate::freebsd_oss::identity::DEVICE_INDEXES && value == expected
            }));
        }
    }

    #[test]
    fn named_device_ids_survive_rescans_and_yield_to_new_pcm_groups() {
        let users = || {
            ["dsp.a", "dsp.b"]
                .into_iter()
                .map(|name| (name.to_owned(), super::UserDevice::test_playback(name)))
                .collect()
        };
        let pcms = || BTreeMap::from([("hdaa0".into(), super::DeviceGroup::Pcm(vec![0]))]);
        let original = super::with_user_groups(pcms(), users(), &BTreeMap::new());
        assert_eq!(original["dsp.a"].object_id(), 1);
        assert_eq!(original["dsp.b"].object_id(), 2);
        let mut catalog = DeviceCatalog { groups: original };
        assert!(
            catalog
                .rescan_with(&[], |previous| Ok(super::with_user_groups(
                    pcms(),
                    users(),
                    previous
                )))
                .changes
                .is_empty()
        );

        let result = catalog.rescan_with(&[], |previous| {
            let mut groups = pcms();
            groups.insert("uaudio0".into(), super::DeviceGroup::Pcm(vec![1]));
            Ok(super::with_user_groups(groups, users(), previous))
        });
        assert_eq!(catalog.groups["dsp.a"].object_id(), 3);
        assert_eq!(catalog.groups["dsp.b"].object_id(), 2);
        assert!(matches!(
            result.changes.as_slice(),
            [
                crate::backend::CatalogChange::Removed { object_id: 1, .. },
                crate::backend::CatalogChange::Added { .. },
                crate::backend::CatalogChange::Added { .. },
            ]
        ));
    }

    #[test]
    fn detach_survives_a_failed_catalog_read() {
        let mut catalog = DeviceCatalog {
            groups: BTreeMap::from([("usb-dac".to_string(), super::DeviceGroup::Pcm(vec![3, 4]))]),
        };

        let result = catalog.rescan_with(&["pcm3".to_string()], |_| Err(nix::errno::Errno::EIO));

        assert_eq!(
            result.changes,
            vec![crate::backend::CatalogChange::Removed {
                object_id: 3,
                diagnostic: "usb-dac ([3, 4]) on detach".into(),
            }]
        );
        assert!(result.error.is_some());
        assert!(catalog.groups.is_empty());
    }

    #[test]
    fn detach_retracts_and_readds_an_identical_replacement() {
        let mut catalog = DeviceCatalog {
            groups: BTreeMap::from([("usb-dac".to_string(), super::DeviceGroup::Pcm(vec![3, 4]))]),
        };

        let result = catalog.rescan_with(&["pcm3".to_string()], |_| {
            Ok(BTreeMap::from([(
                "usb-dac".to_string(),
                super::DeviceGroup::Pcm(vec![3, 4]),
            )]))
        });

        assert!(result.error.is_none());
        assert_eq!(result.changes.len(), 2);
        assert!(matches!(
            &result.changes[0],
            crate::backend::CatalogChange::Removed {
                object_id: 3,
                diagnostic
            } if diagnostic == "usb-dac ([3, 4]) on detach"
        ));
        assert!(matches!(
            &result.changes[1],
            crate::backend::CatalogChange::Added { snapshot, diagnostic }
                if snapshot.key.as_str() == "freebsd-oss:usb-dac"
                    && snapshot.object_id == 3
                    && diagnostic == "usb-dac ([3, 4])"
        ));
    }

    #[test]
    #[ignore = "manual FreeBSD hardware probe"]
    fn delivery_quantum_probe() {
        for unit in [0u32, 1, 6] {
            let node = format!("/dev/dsp{unit}"); // the production string shape
            println!(
                "{}: play {:?}, rec {:?}",
                node,
                super::delivery_quantum(&node, true),
                super::delivery_quantum(&node, false)
            );
        }
    }
}

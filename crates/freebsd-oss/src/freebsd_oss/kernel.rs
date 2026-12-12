use std::sync::LazyLock;

use super::buffer::BufferLimits;
use super::sys::read_sysctl_u32;

pub(super) struct SoundFeatures {
    pub(super) enriched_kqueue: bool,
    pub(super) buffer_limits: BufferLimits,
}

pub(super) static SOUND_FEATURES: LazyLock<SoundFeatures> =
    LazyLock::new(|| SoundFeatures::for_osreldate(read_sysctl_u32("kern.osreldate").unwrap_or(0)));

impl SoundFeatures {
    fn for_osreldate(version: u32) -> Self {
        // Both changes preceded 1501502 on stable/15. On main, 1600019
        // first guarantees enriched kevents and 1600020 also guarantees
        // byte-rate-scaled buffers. Earlier snapshots can share an osreldate.
        match version {
            1_501_502..1_600_000 | 1_600_020.. => Self {
                enriched_kqueue: true,
                buffer_limits: BufferLimits::SCALED,
            },
            1_600_019 => Self {
                enriched_kqueue: true,
                buffer_limits: BufferLimits::FIXED,
            },
            _ => Self {
                enriched_kqueue: false,
                buffer_limits: BufferLimits::FIXED,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn features_follow_unambiguous_branch_revisions() {
        for (version, enriched, scaled) in [
            (0, false, false),
            (1_501_501, false, false),
            (1_501_502, true, true),
            (1_502_000, true, true),
            (1_599_999, true, true),
            (1_600_000, false, false),
            (1_600_018, false, false),
            (1_600_019, true, false),
            (1_600_020, true, true),
        ] {
            let features = SoundFeatures::for_osreldate(version);
            assert_eq!(features.enriched_kqueue, enriched, "{version}");
            assert_eq!(
                features.buffer_limits.max_bytes == BufferLimits::SCALED.max_bytes,
                scaled,
                "{version}"
            );
        }
    }
}

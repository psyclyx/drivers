//! Synthetic modes with two CPU collapse levels.
use qcom_lpm::{ClusterLevel, Config, Encoding, Group, Level, Timing};
const fn timing(us: u32) -> Timing {
    Timing {
        entry_us: us / 4,
        exit_us: us / 2,
        minimum_us: us,
    }
}
/// CPU idle levels.
pub const LEVELS: [Level; 3] = [
    Level {
        id: 1,
        timing: timing(10),
        reset: false,
        broadcast: false,
    },
    Level {
        id: 3,
        timing: timing(100),
        reset: true,
        broadcast: false,
    },
    Level {
        id: 4,
        timing: timing(250),
        reset: true,
        broadcast: true,
    },
];
/// Shared idle levels.
pub const PARENT: [ClusterLevel; 2] = [
    ClusterLevel {
        id: 1,
        min_child: 0,
        notify: false,
        timing: timing(0),
    },
    ClusterLevel {
        id: 4,
        min_child: 2,
        notify: true,
        timing: timing(1000),
    },
];
/// One timer bank per supplied CPU mask.
#[must_use]
pub fn config<const G: usize>(members: [u64; G], online: u64) -> Config<'static, G> {
    Config {
        groups: members.map(|members| Group {
            members,
            levels: &LEVELS,
        }),
        cluster: &PARENT,
        encoding: Encoding {
            shift: 4,
            mask: 0xfff,
        },
        online,
    }
}

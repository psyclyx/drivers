//! Synthetic clock and directional traffic tables shared by control tests.
use google_bigwave::{Bandwidth, Opp, Policy, Revision, Traffic};
pub(crate) const OPP: [Opp; 4] = [
    Opp { units: 0, khz: 0 },
    Opp {
        units: 8000,
        khz: 100_000,
    },
    Opp {
        units: 16000,
        khz: 220_000,
    },
    Opp {
        units: 32000,
        khz: 400_000,
    },
];
pub(crate) const BASE: Bandwidth = Bandwidth {
    read: 100,
    write: 200,
    peak: 450,
};
pub(crate) const ENCODE: Bandwidth = Bandwidth {
    read: 210,
    write: 120,
    peak: 380,
};
pub(crate) const AFBC: Bandwidth = Bandwidth {
    read: 40,
    write: 70,
    peak: 200,
};
pub(crate) const BANDWIDTH: [Traffic; 2] = [
    Traffic {
        units: 8000,
        decode: BASE,
        encode: ENCODE,
        afbc: AFBC,
    },
    Traffic::common(
        32000,
        Bandwidth {
            read: 450,
            write: 500,
            peak: 1000,
        },
    ),
];
pub(crate) fn policy(revision: Revision) -> Policy<'static> {
    Policy::new(revision, &OPP, &BANDWIDTH, 500_000).unwrap()
}

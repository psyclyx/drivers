//! Synthetic display coordinates.
use qbt::{Area, Policy, Radius, Scale};
pub(crate) const POLICY: Policy = Policy {
    area: Area {
        left: 100,
        right: 200,
        top: 300,
        bottom: 400,
    },
    scale: Scale::UNITY,
    radius: Some(Radius { x: 5, y: 7 }),
    events: true,
    intr2: true,
};

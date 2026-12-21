//! Short deterministic simulator deadlines.
use exynos_mfc::Timeouts;
use hw::{
    Bound,
    time::{ms, us},
};

pub(crate) fn fast() -> Timeouts {
    Timeouts {
        command: Bound::new(ms(2), us(25)),
        bus: Bound::new(ms(1), us(20)),
    }
}

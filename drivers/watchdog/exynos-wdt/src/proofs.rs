//! Timer packing and pretimeout properties.
use crate::{
    Counter, Mode,
    regs::{
        EXYNOS_WTCON_DBGACK_MASK, S3C2410_WTCON_DIV16, S3C2410_WTCON_DIV128, S3C2410_WTCON_ENABLE,
        S3C2410_WTCON_INTEN, S3C2410_WTCON_PRESCALE_MASK,
    },
};
#[kani::proof]
fn control() {
    let old: u32 = kani::any();
    let debug: bool = kani::any();
    let ctr = Counter::RESTART;
    let bits = ctr.control(old, Mode::Reset, debug);
    assert_eq!(bits & S3C2410_WTCON_PRESCALE_MASK, 0x2000);
    assert_eq!(bits & S3C2410_WTCON_DIV128, S3C2410_WTCON_DIV16);
    assert_ne!(bits & S3C2410_WTCON_ENABLE, 0);
    assert_eq!(bits & S3C2410_WTCON_INTEN, 0);
    assert_eq!(bits & EXYNOS_WTCON_DBGACK_MASK != 0, debug);
    assert_eq!(bits & 0xff00_0000, old & 0xff00_0000);
}
#[kani::proof]
fn warning() {
    let value: u16 = kani::any();
    let ratio: u8 = kani::any();
    if let Ok(primary) = Counter::new(128, u32::from(value)) {
        assert_eq!(primary.count(), value);
        if let Ok(w) = primary.warning(ratio) {
            assert!(w.count() > 0 && w.count() < value);
            assert_eq!(w.divisor(), primary.divisor());
            assert_eq!(w.window(), 2 * u32::from(w.count()));
        }
    }
}

#[kani::proof]
fn heartbeat_peer() {
    let allowed: u64 = kani::any();
    let cpu: u8 = kani::any();
    let next = crate::heartbeat::peer(allowed, cpu);
    if let Some(peer) = next {
        assert!(cpu < 64 && peer < 64 && cpu != peer);
        let bits = (1u64 << cpu) | (1u64 << peer);
        assert_eq!(allowed & bits, bits);
        let gap = peer.wrapping_sub(cpu).wrapping_sub(1) & 63;
        assert_eq!(
            allowed.rotate_right(u32::from(cpu) + 1) & ((1u64 << gap) - 1),
            0
        );
    } else if cpu < 64 && allowed & (1 << cpu) != 0 {
        assert_eq!(allowed, 1u64 << cpu);
    }
}
#[kani::proof]
fn heartbeat_deadline() {
    use hw::time::Instant;
    let now: u64 = kani::any();
    let then: u64 = kani::any();
    let window: u32 = kani::any();
    let expired =
        crate::heartbeat::expired(Instant::from_nanos(now), Instant::from_nanos(then), window);
    if expired {
        assert!(now > then);
        assert!((now >> 30) - (then >> 30) >= u64::from(window));
    }
    if (now >> 30) > (then >> 30) + u64::from(window) {
        assert!(expired);
    }
}

//! Pure data: capability decoding, the counter arithmetic and the FSB
//! route word. Usable without the driver (a model, a tool reading an
//! HPET dump) and exhaustively checked in `proofs.rs`.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`clock`] | period → frequency, ticks ↔ nanoseconds, `clocks_calc_mult_shift`, `hpet_cnt_ahead`, the `-ETIME` rule, the periodic delta |
//! | [`fsb`] | the 64-bit FSB interrupt route word |
//! | this module | [`Capabilities`] from `HPET_ID`, [`TimerCaps`] from `HPET_Tn_CFG` |

pub mod clock;
pub mod fsb;

use crate::regs::{Id, TnCfg};

pub use clock::{
    HPET_MAX_PERIOD, HPET_MIN_CYCLES, HPET_MIN_PERIOD, HPET_MIN_PROG_DELTA, MAX_DELTA, MultShift,
    cnt_ahead, frequency_hz, next_event_ok, ns_to_ticks, periodic_delta, ticks_to_ns,
};
pub use fsb::FsbRoute;

/// What the General Capabilities register says about the block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities {
    /// `HPET_ID_REV`.
    pub revision: u8,
    /// Number of timers (`NUM_TIM_CAP + 1`, 1..=32).
    pub timers: u8,
    /// `COUNT_SIZE_CAP`: the main counter is 64 bits wide.
    pub counter_64bit: bool,
    /// `LEG_RT_CAP`: legacy replacement routing available.
    pub legacy_routing: bool,
    /// `HPET_ID_VENDOR`.
    pub vendor: u16,
    /// `COUNTER_CLK_PERIOD` in femtoseconds.
    pub period_fs: u32,
}

impl Capabilities {
    /// Decode the two dwords of the General Capabilities register.
    #[inline]
    #[must_use]
    pub fn decode(id: Id, period_fs: u32) -> Self {
        Self {
            revision: id.get(Id::REV) as u8,
            timers: id.get(Id::NUMBER) as u8 + 1,
            counter_64bit: id.is_set(Id::BIT64),
            legacy_routing: id.is_set(Id::LEGSUP),
            vendor: id.get(Id::VENDOR) as u16,
            period_fs,
        }
    }

    /// The low dword this decodes from (a model's view).
    #[inline]
    #[must_use]
    pub fn encode_id(&self) -> Id {
        Id(0)
            .with(Id::REV, u32::from(self.revision))
            .with(Id::NUMBER, u32::from(self.timers.saturating_sub(1)))
            .with(Id::BIT64, u32::from(self.counter_64bit))
            .with(Id::LEGSUP, u32::from(self.legacy_routing))
            .with(Id::VENDOR, u32::from(self.vendor))
    }
}

/// What a timer's configuration register says it can do.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TimerCaps {
    /// `Tn_PER_INT_CAP`.
    pub periodic: bool,
    /// `Tn_SIZE_CAP`: 64-bit comparator.
    pub bits64: bool,
    /// `Tn_FSB_INT_DELCAP`.
    pub fsb: bool,
    /// `Tn_INT_ROUTE_CAP`: one bit per routable I/O APIC input.
    pub route_cap: u32,
    /// `Tn_INT_ROUTE_CNF` as found at boot (the firmware's routing).
    pub boot_route: u8,
}

impl TimerCaps {
    /// Decode a timer's configuration dword and its routing-capability dword.
    #[inline]
    #[must_use]
    pub fn decode(cfg: TnCfg, route_cap: u32) -> Self {
        Self {
            periodic: cfg.is_set(TnCfg::PERIODIC_CAP),
            bits64: cfg.is_set(TnCfg::BIT64_CAP),
            fsb: cfg.is_set(TnCfg::FSB_CAP),
            route_cap,
            boot_route: cfg.get(TnCfg::ROUTE) as u8,
        }
    }

    /// Can the timer be routed to I/O APIC input `pin`?
    #[inline]
    #[must_use]
    pub const fn can_route(&self, pin: u8) -> bool {
        pin < 32 && self.route_cap & (1 << pin) != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn qemu_id_decodes() {
        // QEMU hw/timer/hpet.c: HPET_ID 0x8086a201 (3 timers, 64-bit, legacy).
        let c = Capabilities::decode(Id(0x8086_a201), 10_000_000);
        assert_eq!(c.revision, 1);
        assert_eq!(c.timers, 3);
        assert!(c.counter_64bit);
        assert!(c.legacy_routing);
        assert_eq!(c.vendor, 0x8086);
        assert_eq!(c.encode_id(), Id(0x8086_a201));
        let t = TimerCaps::decode(TnCfg(0x0030 | (2 << 9)), 0x00ff_0104);
        assert!(t.periodic && t.bits64 && !t.fsb);
        assert_eq!(t.boot_route, 2);
        assert!(t.can_route(2) && t.can_route(8) && t.can_route(23));
        assert!(!t.can_route(3) && !t.can_route(32));
    }

    proptest! {
        #[test]
        fn capabilities_roundtrip(raw: u32, period: u32) {
            let c = Capabilities::decode(Id(raw), period);
            // Reserved bit 14 and bits above the fields are dropped.
            let kept = raw & (0xffff_0000 | 0x8000 | 0x2000 | 0x1f00 | 0xff);
            prop_assert_eq!(c.encode_id(), Id(kept));
            prop_assert!(c.timers >= 1 && c.timers <= 32);
        }
    }
}

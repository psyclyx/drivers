//! Interrupts: cause decoding, mask programming, the 82574 MSI-X vector
//! map, and interrupt throttling as pure functions (Linux `netdev.c`:
//! `e1000_intr()`, `e1000_intr_msi()`, `e1000_msix_other()`,
//! `e1000_configure_msix()`, `e1000_irq_enable()`, `e1000_irq_disable()`,
//! `e1000_update_itr()`, `e1000_set_itr()`, `e1000e_write_itr()`; `param.c`
//! `InterruptThrottleRate`).
//!
//! The data path never waits, so everything here is synchronous.

use hw::Mmio;

use crate::quirks::MacType;
use crate::regs::{
    CTRL_EXT, CtrlExt, EIAC_82574, IAM, ICR, ICS, IMC, IMS, ITR, IVAR, IVAR_INT_ALLOC_VALID, Icr,
    Ivar, RCTL, RFCTL, Rctl, Rfctl, STATUS, Status, eitr_82574,
};

/// How the caller wired interrupts (`adapter->int_mode`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntMode {
    /// INTx, shared; `ICR.INT_ASSERTED` tells us if it was ours.
    Legacy,
    /// MSI.
    Msi,
    /// MSI-X with the 82574 three-vector layout (Rx queue 0, Tx queue 0,
    /// other causes).
    MsiX,
}

/// The fixed vector assignment of `e1000_configure_msix()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsixVectors {
    /// Rx queue 0 interrupts.
    pub rx: u8,
    /// Tx queue 0 interrupts.
    pub tx: u8,
    /// Link changes and everything else.
    pub other: u8,
}

impl MsixVectors {
    /// Linux: Rx on 0, Tx on 1, other on 2.
    pub const LINUX: Self = Self {
        rx: 0,
        tx: 1,
        other: 2,
    };
    /// `adapter->num_vectors` in MSI-X mode.
    pub const COUNT: usize = 3;
}

/// What an `ICR` read means to the driver (the branches of `e1000_intr()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IrqEvents {
    /// The device asserted the interrupt (`INT_ASSERTED`); clear on a
    /// shared legacy line means "not ours".
    pub asserted: bool,
    /// Link status change: run the watchdog (`mac.get_link_status = true`).
    pub link_change: bool,
    /// Receive work (`RXT0`, `RXDMT0`, `RXQ0`, `RXO`, `RXSEQ`).
    pub rx: bool,
    /// Transmit work (`TXDW`, `TXQ0`).
    pub tx: bool,
    /// Receiver overrun (`RXO`): descriptors ran out.
    pub rx_overrun: bool,
    /// Rx sequence error (`RXSEQ`), treated like LSC by Linux.
    pub rx_seq_error: bool,
    /// Uncorrectable ECC error (`ECCER`, PCH-LPT+): reset.
    pub ecc_error: bool,
    /// Other MSI-X cause (`OTHER`).
    pub other: bool,
}

/// Decode an `ICR` value. `mac` decides whether bit 22 is `ECCER` (PCH-LPT
/// and later) or `TXQ0`.
#[inline]
#[must_use]
pub fn decode_icr(icr: Icr, mac: MacType) -> IrqEvents {
    let bit22_is_ecc = crate::chip::Chip::of(mac).icr_ecc;
    IrqEvents {
        asserted: icr.is_set(Icr::INT_ASSERTED),
        link_change: icr.is_set(Icr::LSC),
        rx: icr.is_set(Icr::RXT0)
            || icr.is_set(Icr::RXDMT0)
            || icr.is_set(Icr::RXQ0)
            || icr.is_set(Icr::RXO)
            || icr.is_set(Icr::RXSEQ),
        tx: icr.is_set(Icr::TXDW) || (!bit22_is_ecc && icr.is_set(Icr::TXQ0)),
        rx_overrun: icr.is_set(Icr::RXO),
        rx_seq_error: icr.is_set(Icr::RXSEQ),
        ecc_error: bit22_is_ecc && icr.is_set(Icr::ECCER),
        other: icr.is_set(Icr::OTHER),
    }
}

/// `adapter->eiac_mask` in MSI-X mode: the queue causes the hardware
/// auto-clears (`RXQ0 | TXQ0`, `e1000_configure_msix()`).
#[inline]
#[must_use]
pub fn eiac_mask() -> Icr {
    Icr(0).with(Icr::RXQ0, 1).with(Icr::TXQ0, 1)
}

/// What [`IrqHandle::take_irq`] read and acknowledged: a plain value the
/// owner hands to [`Controller::on_irq`](crate::ctrl::Controller::on_irq)
/// and to its queues.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// The raw `ICR` value read.
    pub icr: Icr,
    /// What it means.
    pub events: IrqEvents,
    /// The receiver was stopped because the link changed with
    /// `FLAG_RX_NEEDS_RESTART` (`e1000_intr()`); the watchdog restarts it.
    pub rx_stopped: bool,
}

/// The interrupt context: a register handle and the masks fixed at
/// attach, nothing else (`docs/cohesion-pass-4.md` D5.2). Cheap to clone
/// into an interrupt handler; [`take_irq`](Self::take_irq) takes no `hal`,
/// so it cannot wait or log.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    mac: MacType,
    msix: bool,
    rx_needs_restart: bool,
}

impl<M: Mmio> IrqHandle<M> {
    /// A handle over `regs` for a `mac` wired as `mode`; `rx_needs_restart`
    /// is `FLAG_RX_NEEDS_RESTART`.
    #[must_use]
    pub const fn new(regs: M, mac: MacType, mode: IntMode, rx_needs_restart: bool) -> Self {
        Self {
            regs,
            mac,
            msix: matches!(mode, IntMode::MsiX),
            rx_needs_restart,
        }
    }

    /// The top of `e1000_intr()` / `e1000_intr_msi()` / `e1000_msix_other()`:
    /// read (and so clear) `ICR`; in MSI-X mode re-set the auto-cleared
    /// queue causes so their vectors still see them; on a link change
    /// with `FLAG_RX_NEEDS_RESTART` and `STATUS.LU`, stop the receiver
    /// until the watchdog restarts it.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let icr = read_icr(&self.regs);
        let events = decode_icr(icr, self.mac);
        if self.msix && icr.intersects(eiac_mask()) {
            set_causes(&self.regs, icr.and(eiac_mask()));
        }
        let mut rx_stopped = false;
        if (events.link_change || events.rx_seq_error)
            && self.rx_needs_restart
            && self.regs.read(STATUS).is_set(Status::LU)
        {
            self.regs.modify(RCTL, |r| r.without(Rctl::EN));
            rx_stopped = true;
        }
        Irq {
            icr,
            events,
            rx_stopped,
        }
    }

    /// Re-arm the "other" vector after its handler in MSI-X mode
    /// (`e1000_msix_other()`: `ew32(IMS, E1000_IMS_OTHER | IMS_OTHER_MASK)`).
    #[inline]
    pub fn rearm_other(&self) {
        unmask(&self.regs, Icr(0).with(Icr::OTHER, 1).or(Icr::OTHER_MASK));
    }

    /// Re-arm a queue vector after its handler (`ew32(IMS, ring->ims_val)`).
    #[inline]
    pub fn rearm_queue(&self, causes: Icr) {
        unmask(&self.regs, causes);
    }
}

/// Read and clear `ICR` (reading auto-masks when `CTRL_EXT.IAME` is set).
#[inline]
pub fn read_icr<M: Mmio>(regs: &M) -> Icr {
    regs.read(ICR)
}

/// `e1000_irq_enable()`: the masks Linux arms per interrupt mode.
pub fn irq_enable<M: Mmio>(regs: &M, mode: IntMode, eiac_mask: Icr, mac: MacType) {
    match mode {
        IntMode::MsiX => {
            regs.write(EIAC_82574, eiac_mask.and(Icr::EIAC_MASK_82574).0);
            regs.write(
                IMS,
                eiac_mask.or(Icr(0).with(Icr::OTHER, 1)).or(Icr::OTHER_MASK),
            );
        }
        _ if crate::chip::Chip::of(mac).icr_ecc => {
            regs.write(IMS, Icr::ENABLE_MASK.or(Icr(0).with(Icr::ECCER, 1)));
        }
        _ => regs.write(IMS, Icr::ENABLE_MASK),
    }
    let _ = regs.read(crate::regs::STATUS);
}

/// `e1000_irq_disable()`: mask everything (and clear `EIAC` in MSI-X mode).
pub fn irq_disable<M: Mmio>(regs: &M, msix: bool) {
    regs.write(IMC, Icr::ALL);
    if msix {
        regs.write(EIAC_82574, 0);
    }
    let _ = regs.read(crate::regs::STATUS);
}

/// `e1000_configure_msix()`: `RFCTL.ACK_DIS` on 82574 ("spurious
/// interrupts"), the three `EITR`s, `IVAR`, and `CTRL_EXT` (`PBA_CLR`,
/// `EIAME`, not `IAME`). Returns the `eiac_mask` (`RXQ0 | TXQ0`).
pub fn configure_msix<M: Mmio>(
    regs: &M,
    mac: MacType,
    vectors: MsixVectors,
    rx_itr: u32,
    tx_itr: u32,
) -> Icr {
    if crate::chip::Chip::of(mac).msix_ack_dis {
        regs.modify(RFCTL, |r| r.with(Rfctl::ACK_DIS, 1));
    }
    let rx_val = eitr_value(rx_itr);
    let tx_val = eitr_value(tx_itr);
    regs.write(eitr_82574(usize::from(vectors.rx)), rx_val);
    regs.write(eitr_82574(usize::from(vectors.tx)), tx_val);
    regs.write(eitr_82574(usize::from(vectors.other)), rx_val);
    let ivar = Ivar(0)
        .with(Ivar::RXQ0, IVAR_INT_ALLOC_VALID | u32::from(vectors.rx))
        .with(Ivar::TXQ0, IVAR_INT_ALLOC_VALID | u32::from(vectors.tx))
        .with(Ivar::OTHER, IVAR_INT_ALLOC_VALID | u32::from(vectors.other))
        // Cause Tx interrupts on every write back
        .with(Ivar::TX_INT_EVERY_WB, 1);
    regs.write(IVAR, ivar);
    // enable MSI-X PBA support
    regs.modify(CTRL_EXT, |c| {
        c.without(CtrlExt::IAME)
            .with(CtrlExt::PBA_CLR, 1)
            .with(CtrlExt::EIAME, 1)
    });
    let _ = regs.read(crate::regs::STATUS);
    eiac_mask()
}

/// `e1000_configure_rx()`'s interrupt setup: auto-mask on `ICR` read.
pub fn enable_auto_mask<M: Mmio>(regs: &M) {
    regs.modify(CTRL_EXT, |c| c.with(CtrlExt::IAME, 1));
    regs.write(IAM, u32::MAX);
}

/// Set interrupt causes (`ICS`), e.g. `LSC` to kick the watchdog
/// (`e1000e_trigger_lsc()`) or `RXDMT0` to make sure the Rx ring is cleaned.
pub fn set_causes<M: Mmio>(regs: &M, causes: Icr) {
    regs.write(ICS, causes);
}

/// Re-arm a vector's causes after an MSI-X handler (`ew32(IMS, ims_val)`).
pub fn unmask<M: Mmio>(regs: &M, causes: Icr) {
    regs.write(IMS, causes);
}

/// Program the throttle: `ITR` in legacy/MSI mode, every `EITR` in MSI-X
/// (`e1000e_write_itr()`). `itr` is in interrupts per second, 0 = off.
pub fn write_itr<M: Mmio>(regs: &M, msix: bool, itr: u32) {
    let v = eitr_value(itr);
    if msix {
        for vector in 0..MsixVectors::COUNT {
            regs.write(eitr_82574(vector), v);
        }
    } else {
        regs.write(ITR, v);
    }
}

/// Interrupts per second to the register encoding (256 ns units):
/// `1000000000 / (itr * 256)`, 0 for 0.
#[inline]
#[must_use]
pub const fn eitr_value(itr: u32) -> u32 {
    if itr == 0 {
        0
    } else {
        1_000_000_000 / (itr * 256)
    }
}

/// The register encoding `e1000_configure_msix()` uses when `itr_val` is
/// 0: 1 (minimum throttle), not 0.
#[inline]
#[must_use]
pub const fn eitr_value_min1(itr: u32) -> u32 {
    if itr == 0 { 1 } else { eitr_value(itr) }
}

/// `enum latency_range`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum LatencyRange {
    /// 70000 interrupts/s.
    Lowest = 0,
    /// 20000 interrupts/s (50 µs).
    #[default]
    Low = 1,
    /// 4000 interrupts/s (250 µs).
    Bulk = 2,
}

impl LatencyRange {
    /// The interrupt rate `e1000_set_itr()` maps a range to.
    #[must_use]
    pub const fn ints_per_sec(self) -> u32 {
        match self {
            LatencyRange::Lowest => 70000,
            LatencyRange::Low => 20000,
            LatencyRange::Bulk => 4000,
        }
    }
}

/// `e1000_update_itr()`: the next latency range from the packets and bytes
/// handled since the last interrupt.
#[must_use]
pub const fn update_itr(current: LatencyRange, packets: u32, bytes: u32) -> LatencyRange {
    if packets == 0 {
        return current;
    }
    let per_packet = bytes / packets;
    match current {
        LatencyRange::Lowest => {
            // handle TSO and jumbo frames
            if per_packet > 8000 {
                LatencyRange::Bulk
            } else if packets < 5 && bytes > 512 {
                LatencyRange::Low
            } else {
                current
            }
        }
        LatencyRange::Low => {
            if bytes > 10000 {
                // this if handles the TSO accounting
                if per_packet > 8000 || packets < 10 || per_packet > 1200 {
                    LatencyRange::Bulk
                } else if packets > 35 {
                    LatencyRange::Lowest
                } else {
                    current
                }
            } else if per_packet > 2000 {
                LatencyRange::Bulk
            } else if packets <= 2 && bytes < 512 {
                LatencyRange::Lowest
            } else {
                current
            }
        }
        LatencyRange::Bulk => {
            if bytes > 25000 {
                if packets > 35 {
                    LatencyRange::Low
                } else {
                    current
                }
            } else if bytes < 6000 {
                LatencyRange::Low
            } else {
                current
            }
        }
    }
}

/// Adaptive interrupt moderation state (`adapter->itr`, `itr_setting`,
/// `tx_itr`, `rx_itr`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Itr {
    /// Current rate in interrupts/s (0 = off).
    pub itr: u32,
    /// The `InterruptThrottleRate` setting: 0 off, 1 dynamic, 3 dynamic
    /// conservative, 4 simplified, 100..100000 fixed.
    pub setting: u32,
    /// Tx latency range.
    pub tx_itr: LatencyRange,
    /// Rx latency range.
    pub rx_itr: LatencyRange,
}

impl Itr {
    /// `param.c` `InterruptThrottleRate` handling: `DEFAULT_ITR` is 3
    /// (dynamic conservative) starting at 20000; 1 and 4 also start at
    /// 20000; 0 is off; a fixed value is itself (clamped to 100..100000).
    #[must_use]
    pub const fn from_setting(setting: u32) -> Self {
        let itr = match setting {
            0 => 0,
            1 | 3 | 4 => 20000,
            v if v < 100 => 100,
            v if v > 100_000 => 100_000,
            v => v,
        };
        Self {
            itr,
            setting,
            tx_itr: LatencyRange::Low,
            rx_itr: LatencyRange::Low,
        }
    }

    /// Linux's default (`DEFAULT_ITR` = 3).
    pub const LINUX_DEFAULT: Self = Self::from_setting(3);

    /// Is adaptive moderation in effect (`itr_setting & 0x3`)?
    #[must_use]
    pub const fn is_adaptive(&self) -> bool {
        self.setting & 0x3 != 0
    }

    /// `e1000_set_itr()`: compute the next rate from this interrupt's
    /// traffic. Returns the new rate to program if it changed.
    /// `gigabit` is `link_speed == SPEED_1000`; `aim_disabled` is
    /// `FLAG2_DISABLE_AIM`.
    pub fn step(
        &mut self,
        gigabit: bool,
        aim_disabled: bool,
        tx_packets: u32,
        tx_bytes: u32,
        rx_packets: u32,
        rx_bytes: u32,
    ) -> Option<u32> {
        let new_itr = if !gigabit {
            // for non-gigabit speeds, just fix the interrupt rate at 4000
            4000
        } else if aim_disabled {
            0
        } else {
            self.tx_itr = update_itr(self.tx_itr, tx_packets, tx_bytes);
            // conservative mode (itr 3) eliminates the lowest_latency setting
            if self.setting == 3 && self.tx_itr == LatencyRange::Lowest {
                self.tx_itr = LatencyRange::Low;
            }
            self.rx_itr = update_itr(self.rx_itr, rx_packets, rx_bytes);
            if self.setting == 3 && self.rx_itr == LatencyRange::Lowest {
                self.rx_itr = LatencyRange::Low;
            }
            self.rx_itr.max(self.tx_itr).ints_per_sec()
        };
        if new_itr == self.itr {
            return None;
        }
        // this attempts to bias the interrupt rate towards Bulk by adding
        // intermediate steps when interrupt rate is increasing
        let new_itr = if new_itr > self.itr {
            (self.itr + (new_itr >> 2)).min(new_itr)
        } else {
            new_itr
        };
        self.itr = new_itr;
        Some(new_itr)
    }
}

/// The "simple mode" rate (`itr_setting == 4`) from the watchdog's
/// good-octet deltas: symmetric traffic gets 2000, fully asymmetric 8000.
#[must_use]
pub const fn simple_itr(gotc: u32, gorc: u32) -> u32 {
    let goc = (gotc + gorc) / 10000;
    let dif = gotc.abs_diff(gorc) / 10000;
    match (dif * 6000).checked_div(goc) {
        Some(q) => q + 2000,
        None => 8000,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn itr_encoding() {
        assert_eq!(eitr_value(20000), 195);
        assert_eq!(eitr_value(4000), 976);
        assert_eq!(eitr_value(0), 0);
        assert_eq!(eitr_value_min1(0), 1);
        assert_eq!(Itr::LINUX_DEFAULT.itr, 20000);
        assert_eq!(Itr::from_setting(0).itr, 0);
        assert_eq!(Itr::from_setting(50).itr, 100);
        assert_eq!(Itr::from_setting(8000).itr, 8000);
        assert!(Itr::from_setting(3).is_adaptive() && !Itr::from_setting(4).is_adaptive());
    }

    #[test]
    fn update_itr_follows_linux() {
        use LatencyRange::*;
        assert_eq!(update_itr(Low, 0, 0), Low);
        assert_eq!(update_itr(Lowest, 1, 9000), Bulk);
        assert_eq!(update_itr(Lowest, 2, 600), Low);
        assert_eq!(update_itr(Lowest, 10, 600), Lowest);
        assert_eq!(update_itr(Low, 5, 20000), Bulk);
        assert_eq!(update_itr(Low, 40, 20000), Lowest);
        // 20 packets of 1000 B: not < 10 packets, not > 1200 B/pkt, not > 35 packets: stays.
        assert_eq!(update_itr(Low, 20, 20000), Low);
        assert_eq!(update_itr(Low, 2, 5000), Bulk); // 2500 B/pkt
        assert_eq!(update_itr(Low, 1, 100), Lowest);
        assert_eq!(update_itr(Bulk, 40, 30000), Low);
        assert_eq!(update_itr(Bulk, 10, 30000), Bulk);
        assert_eq!(update_itr(Bulk, 3, 1000), Low);
        assert_eq!(update_itr(Bulk, 3, 10000), Bulk);
    }

    #[test]
    fn set_itr_steps_toward_bulk() {
        let mut itr = Itr::LINUX_DEFAULT;
        // Non-gigabit: 4000, decreasing goes straight there.
        assert_eq!(itr.step(false, false, 1, 1, 1, 1), Some(4000));
        assert_eq!(itr.step(false, false, 1, 1, 1, 1), None);
        // Gigabit, bulk traffic keeps 4000.
        assert_eq!(itr.step(true, false, 10, 30000, 10, 30000), None);
        // Small packets: toward lowest... but conservative caps at Low = 20000,
        // increasing by a quarter: 4000 + 5000 = 9000.
        let r = itr.step(true, false, 1, 100, 1, 100);
        assert_eq!(r, Some(9000));
        assert_eq!(itr.rx_itr, LatencyRange::Low);
        let mut itr1 = Itr::from_setting(1);
        itr1.itr = 20000;
        assert_eq!(
            itr1.step(true, false, 1, 100, 1, 100),
            Some(20000 + 70000 / 4)
        );
        assert_eq!(itr1.step(true, true, 1, 100, 1, 100), Some(0));
        assert_eq!(simple_itr(0, 0), 8000);
        assert_eq!(simple_itr(100_000, 100_000), 2000);
        assert_eq!(simple_itr(100_000, 0), 8000);
    }

    #[test]
    fn icr_decoding() {
        let ev = decode_icr(Icr(0x8000_0084), MacType::I82574);
        assert!(ev.asserted && ev.link_change && ev.rx && !ev.tx);
        let ev = decode_icr(Icr(0x0040_0001), MacType::I82574);
        assert!(ev.tx && !ev.ecc_error);
        let ev = decode_icr(Icr(0x0040_0000), MacType::PchLpt);
        assert!(ev.ecc_error && !ev.tx);
        assert!(decode_icr(Icr(0x40), MacType::I82574).rx_overrun);
    }
}

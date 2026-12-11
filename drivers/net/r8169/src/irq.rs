//! Interrupts and interrupt coalescing as pure functions and register
//! sequences (Linux `rtl_set_irq_mask()`, `rtl_get_events()`,
//! `rtl_ack_events()`, `rtl_irq_enable()`, `rtl_irq_disable()`,
//! `rtl8169_irq_mask_and_ack()`, `rtl8169_interrupt()`, `rtl_coalesce_info`,
//! `rtl_get_coalesce()`, `rtl_set_coalesce()`).
//!
//! The 8169/8168/8101 have 16-bit `IntrMask`/`IntrStatus`; the 8125 has
//! 32-bit ones at different offsets, and with more than one MSI-X vector
//! the mask/status are per-vector through `IMR_SET/CLEAR_VEC_MAP_REG` and
//! `ISR_VEC_MAP_REG`. The data path never waits, so everything here is
//! synchronous.

use hw::Mmio;

use eth::Speed;

use crate::chip::Chip;
use crate::error::{Error, Invalid, Unsupported};
use crate::regs::{
    IMR_CLEAR_VEC_MAP_REG, IMR_SET_VEC_MAP_REG, INTR_MASK, INTR_MASK_8125, INTR_STATUS,
    INTR_STATUS_8125, ISR_VEC_MAP_REG, IntrStatus, cpcmd,
};

/// How the interrupt registers are reached (`rtl_is_8125()` and `irq_nvecs`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IrqRegs {
    /// 16-bit `IntrMask`/`IntrStatus` at `0x3c`/`0x3e`.
    Legacy16,
    /// 32-bit `IntrMask_8125`/`IntrStatus_8125` at `0x38`/`0x3c`, one vector.
    Wide32,
    /// 8125 with several vectors: `IMR_SET/CLEAR_VEC_MAP_REG`, `ISR_VEC_MAP_REG`.
    VecMap,
}

impl IrqRegs {
    /// Which register set `ver` with `nvecs` vectors uses.
    #[must_use]
    pub const fn for_chip(chip: &Chip, nvecs: u32) -> Self {
        if chip.is_8125() {
            if nvecs > 1 {
                Self::VecMap
            } else {
                Self::Wide32
            }
        } else {
            Self::Legacy16
        }
    }
}

/// `rtl_set_irq_mask()`: the causes the driver unmasks.
#[must_use]
pub const fn irq_mask(chip: &Chip, nvecs: u32, num_rx_rings: u32) -> IntrStatus {
    if nvecs > 1 {
        let mut m = IntrStatus(0)
            .with(IntrStatus::LINK_CHG_8125, 1)
            .with(IntrStatus::TOK_Q0, 1)
            .0;
        let mut i = 0;
        while i < num_rx_rings {
            m |= 1 << i;
            i += 1;
        }
        IntrStatus(m)
    } else {
        let mut m = IntrStatus(0)
            .with(IntrStatus::RX_OK, 1)
            .with(IntrStatus::RX_ERR, 1)
            .with(IntrStatus::TX_OK, 1)
            .with(IntrStatus::TX_ERR, 1)
            .with(IntrStatus::LINK_CHG, 1);
        if chip.is_8169() {
            m = m
                .with(IntrStatus::SYS_ERR, 1)
                .with(IntrStatus::RX_FIFO_OVER, 1);
        }
        m
    }
}

/// `rtl_get_events()`.
#[inline]
pub fn get_events<M: Mmio>(regs: &M, kind: IrqRegs) -> IntrStatus {
    match kind {
        IrqRegs::Legacy16 => IntrStatus(u32::from(regs.read(INTR_STATUS))),
        IrqRegs::Wide32 | IrqRegs::VecMap => IntrStatus(regs.read(INTR_STATUS_8125)),
    }
}

/// `rtl_ack_events()`: write-1-to-clear.
#[inline]
pub fn ack_events<M: Mmio>(regs: &M, kind: IrqRegs, bits: IntrStatus) {
    match kind {
        IrqRegs::Legacy16 => regs.write(INTR_STATUS, bits.0 as u16),
        IrqRegs::Wide32 => regs.write(INTR_STATUS_8125, bits.0),
        IrqRegs::VecMap => regs.write(ISR_VEC_MAP_REG, bits.0),
    }
}

/// `rtl_irq_disable()`.
#[inline]
pub fn irq_disable<M: Mmio>(regs: &M, kind: IrqRegs) {
    match kind {
        IrqRegs::Legacy16 => regs.write(INTR_MASK, 0),
        IrqRegs::Wide32 => regs.write(INTR_MASK_8125, 0),
        IrqRegs::VecMap => regs.write(IMR_CLEAR_VEC_MAP_REG, u32::MAX),
    }
}

/// `rtl_irq_enable()`.
#[inline]
pub fn irq_enable<M: Mmio>(regs: &M, kind: IrqRegs, mask: IntrStatus) {
    match kind {
        IrqRegs::Legacy16 => regs.write(INTR_MASK, mask.0 as u16),
        IrqRegs::Wide32 => regs.write(INTR_MASK_8125, mask.0),
        IrqRegs::VecMap => regs.write(IMR_SET_VEC_MAP_REG, mask.0),
    }
}

/// `rtl8169_disable_hw_interrupt_msix()`: mask one vector.
#[inline]
pub fn disable_vector<M: Mmio>(regs: &M, message_id: u32) {
    regs.write(IMR_CLEAR_VEC_MAP_REG, 1 << message_id);
}
/// `rtl8169_clear_hw_isr()`: acknowledge one vector.
#[inline]
pub fn clear_vector<M: Mmio>(regs: &M, message_id: u32) {
    regs.write(ISR_VEC_MAP_REG, 1 << message_id);
}
/// `rtl8169_enable_hw_interrupt_msix()`: unmask one vector.
#[inline]
pub fn enable_vector<M: Mmio>(regs: &M, message_id: u32) {
    regs.write(IMR_SET_VEC_MAP_REG, 1 << message_id);
}

/// What `rtl8169_interrupt()` concluded from a status read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq {
    /// `IntrStatus` read all ones: the device has left the bus (nothing
    /// else in the value is meaningful).
    pub gone: bool,
    /// The raw status.
    pub status: IntrStatus,
    /// The interrupt was ours (`status & irq_mask != 0`); false means
    /// `IRQ_NONE` on a shared line.
    pub ours: bool,
    /// `SYSErr` on an 8169 (`rtl8169_pcierr_interrupt()`): the caller reads
    /// and clears `PCI_STATUS` and resets.
    pub pci_error: bool,
    /// `LinkChg`: re-check the link.
    pub link_change: bool,
    /// Receive work (`RxOK`, `RxErr`, `RxOverflow`, `RxFIFOOver`, `RxDescUnavail`).
    pub rx: bool,
    /// Transmit work (`TxOK`, `TxErr`, `TxDescUnavail`).
    pub tx: bool,
    /// `RxOverflow` / `RxFIFOOver`: the ring or FIFO ran out.
    pub rx_overflow: bool,
    /// `TxDescUnavail`.
    pub tx_desc_unavail: bool,
}

/// Decode a status word against the unmasked causes
/// (`rtl8169_interrupt()`'s branches, minus the all-ones "gone" check the
/// controller does first).
#[must_use]
pub fn decode_events(status: IntrStatus, mask: IntrStatus, is_8169: bool) -> Irq {
    let ours = status.0 & mask.0 != 0;
    let pci_error = status.is_set(IntrStatus::SYS_ERR) && is_8169;
    Irq {
        status,
        gone: false,
        ours,
        pci_error,
        link_change: status.is_set(IntrStatus::LINK_CHG)
            || status.is_set(IntrStatus::LINK_CHG_8125),
        rx: status.is_set(IntrStatus::RX_OK)
            || status.is_set(IntrStatus::RX_ERR)
            || status.is_set(IntrStatus::RX_OVERFLOW)
            || status.is_set(IntrStatus::RX_FIFO_OVER),
        tx: status.is_set(IntrStatus::TX_OK)
            || status.is_set(IntrStatus::TX_ERR)
            || status.is_set(IntrStatus::TX_DESC_UNAVAIL),
        rx_overflow: status.is_set(IntrStatus::RX_OVERFLOW)
            || status.is_set(IntrStatus::RX_FIFO_OVER),
        tx_desc_unavail: status.is_set(IntrStatus::TX_DESC_UNAVAIL),
    }
}

// ---------------------------------------------------------------------------
// Coalescing (`IntrMitigate`, `CPlusCmd[1:0]`)
// ---------------------------------------------------------------------------

/// `RTL_COALESCE_T_MAX`: the 4-bit timer fields.
pub const COALESCE_T_MAX: u32 = 0x0f;
/// `RTL_COALESCE_FRAME_MAX`: `T_MAX * 4` frames (the fields count in units of 4).
pub const COALESCE_FRAME_MAX: u32 = COALESCE_T_MAX * 4;

/// A coalescing setting (`struct ethtool_coalesce`'s four r8169 fields).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Coalesce {
    /// `tx_coalesce_usecs`.
    pub tx_usecs: u32,
    /// `tx_max_coalesced_frames`.
    pub tx_frames: u32,
    /// `rx_coalesce_usecs`.
    pub rx_usecs: u32,
    /// `rx_max_coalesced_frames`.
    pub rx_frames: u32,
}

/// `rtl_coalesce_info`: the timer unit in nanoseconds for `CPlusCmd[1:0]`
/// = 0..4 at `speed` ("produce array with base delay *1, *8, *8*2, *8*2*2").
/// `None` for a speed the table lacks (`-ELNRNG`); an unknown speed uses
/// the first (gigabit) row.
#[must_use]
pub const fn coalesce_scales(chip: &Chip, speed: Option<Speed>) -> Option<[u32; 4]> {
    let base = match speed {
        None | Some(Speed::M1000) => {
            if chip.is_8169() {
                320
            } else {
                5000
            }
        }
        Some(Speed::M100) => 2560,
        Some(Speed::M10) => 40960,
        // rtl_coalesce_info has no row: -ELNRNG
        Some(_) => return None,
    };
    Some([base, 8 * base, 16 * base, 32 * base])
}

/// `rtl_get_coalesce()`: decode `IntrMitigate` with the scale `CPlusCmd[1:0]`
/// selects. `None` for an 8125 (`-EOPNOTSUPP`).
#[must_use]
pub fn coalesce_decode(
    chip: &Chip,
    speed: Option<Speed>,
    cp01: u16,
    intrmit: u16,
) -> Option<Coalesce> {
    if chip.is_8125() {
        return None;
    }
    let scale = coalesce_scales(chip, speed)?[usize::from(cp01 & 3)];
    let field = |shift: u32| u32::from((intrmit >> shift) & 0xf);
    let tx_us = field(12);
    let tx_fr = field(8);
    let rx_us = field(4);
    let rx_fr = field(0);
    Some(Coalesce {
        tx_usecs: (tx_us * scale).div_ceil(1000),
        // "ethtool_coalesce states usecs and max_frames must not both be 0"
        tx_frames: if tx_us != 0 || tx_fr != 0 {
            tx_fr * 4
        } else {
            1
        },
        rx_usecs: (rx_us * scale).div_ceil(1000),
        rx_frames: if rx_us != 0 || rx_fr != 0 {
            rx_fr * 4
        } else {
            1
        },
    })
}

/// What `rtl_set_coalesce()` programs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoalesceRegs {
    /// `IntrMitigate`.
    pub intrmit: u16,
    /// `CPlusCmd[1:0]` (the timer scale).
    pub cp01: u16,
    /// `PktCntrDisable` in `CPlusCmd` ("Meaning of PktCntrDisable bit changed
    /// from RTL8168e-vl"): `Some(disable)` on `is_8168evl_up()` chips.
    pub pkt_cntr_disable: Option<bool>,
}

/// `rtl_coalesce_choose_scale()`: the smallest scale whose 15-step timer
/// covers `usec`, as `(cp01, scale_ns)`.
#[must_use]
pub const fn coalesce_choose_scale(scales: [u32; 4], usec: u32) -> Option<(u16, u32)> {
    let mut i = 0;
    while i < 4 {
        if usec <= scales[i] * COALESCE_T_MAX / 1000 {
            return Some((i as u16, scales[i]));
        }
        i += 1;
    }
    None
}

/// `rtl_set_coalesce()` as a pure function.
pub fn coalesce_encode(
    chip: &Chip,
    speed: Option<Speed>,
    c: Coalesce,
) -> Result<CoalesceRegs, Error> {
    if chip.is_8125() {
        return Err(Unsupported::Feature.into());
    }
    let mut rx_fr = c.rx_frames;
    let mut tx_fr = c.tx_frames;
    if rx_fr > COALESCE_FRAME_MAX || tx_fr > COALESCE_FRAME_MAX {
        return Err(Invalid::Coalesce.into());
    }
    let scales = coalesce_scales(chip, speed).ok_or(Invalid::Coalesce)?;
    let coal_usec_max = c.rx_usecs.max(c.tx_usecs);
    let (cp01, scale) = coalesce_choose_scale(scales, coal_usec_max).ok_or(Invalid::Coalesce)?;
    // Accept max_frames=1 we returned in rtl_get_coalesce.
    if rx_fr == 1 {
        rx_fr = 0;
    }
    if tx_fr == 1 {
        tx_fr = 0;
    }
    // HW requires time limit to be set if frame limit is set.
    if (tx_fr != 0 && c.tx_usecs == 0) || (rx_fr != 0 && c.rx_usecs == 0) {
        return Err(Invalid::Coalesce.into());
    }
    let mut w: u16 = 0;
    w |= (tx_fr.div_ceil(4) as u16 & 0xf) << 8;
    w |= rx_fr.div_ceil(4) as u16 & 0xf;
    let units = (c.tx_usecs * 1000).div_ceil(scale);
    w |= (units as u16 & 0xf) << 12;
    let units = (c.rx_usecs * 1000).div_ceil(scale);
    w |= (units as u16 & 0xf) << 4;
    Ok(CoalesceRegs {
        intrmit: w,
        cp01,
        pkt_cntr_disable: chip.evl.then_some(rx_fr == 0 && tx_fr == 0),
    })
}

/// `CPlusCmd` after `rtl_set_coalesce()`: the scale bits replaced and
/// `PktCntrDisable` set or cleared.
#[inline]
#[must_use]
pub const fn apply_coalesce_cp_cmd(cp_cmd: u16, regs: CoalesceRegs) -> u16 {
    let mut v = (cp_cmd & !cpcmd::INTT_MASK) | regs.cp01;
    match regs.pkt_cntr_disable {
        Some(true) => v |= cpcmd::PKT_CNTR_DISABLE,
        Some(false) => v &= !cpcmd::PKT_CNTR_DISABLE,
        None => {}
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::MacVersion;
    use proptest::prelude::*;

    #[test]
    fn masks_follow_rtl_set_irq_mask() {
        assert_eq!(irq_mask(Chip::of(MacVersion::V46), 1, 1).0, 0x002f);
        assert_eq!(irq_mask(Chip::of(MacVersion::V05), 1, 1).0, 0x806f);
        assert_eq!(irq_mask(Chip::of(MacVersion::V63), 1, 1).0, 0x002f);
        assert_eq!(
            irq_mask(Chip::of(MacVersion::V80), 32, 4).0,
            (1 << 29) | (1 << 8) | 0xf
        );
        assert_eq!(
            IrqRegs::for_chip(Chip::of(MacVersion::V46), 1),
            IrqRegs::Legacy16
        );
        assert_eq!(
            IrqRegs::for_chip(Chip::of(MacVersion::V63), 1),
            IrqRegs::Wide32
        );
        assert_eq!(
            IrqRegs::for_chip(Chip::of(MacVersion::V80), 30),
            IrqRegs::VecMap
        );
        let ev = decode_events(
            IntrStatus(0x8021),
            irq_mask(Chip::of(MacVersion::V05), 1, 1),
            true,
        );
        assert!(ev.ours && ev.pci_error && ev.link_change && ev.rx && !ev.tx);
        let ev = decode_events(
            IntrStatus(0x8000),
            irq_mask(Chip::of(MacVersion::V46), 1, 1),
            false,
        );
        assert!(
            !ev.ours && !ev.pci_error,
            "8168 SYSErr is not a PCI error and not unmasked"
        );
        let ev = decode_events(
            IntrStatus(0x0084),
            irq_mask(Chip::of(MacVersion::V46), 1, 1),
            false,
        );
        assert!(ev.ours && ev.tx && ev.tx_desc_unavail && !ev.rx);
    }

    #[test]
    fn coalesce_matches_linux_examples() {
        // 8168 at gigabit, CPlusCmd[1:0] = 0: 5 us units.
        let regs = coalesce_encode(
            Chip::of(MacVersion::V46),
            Some(Speed::M1000),
            Coalesce {
                tx_usecs: 50,
                tx_frames: 4,
                rx_usecs: 10,
                rx_frames: 8,
            },
        )
        .unwrap();
        assert_eq!(regs.cp01, 0);
        // tx: 10 units (50 us / 5 us), 1 frame unit; rx: 2 units, 2 frame units.
        assert_eq!(regs.intrmit, (10 << 12) | (1 << 8) | (2 << 4) | 2);
        assert_eq!(regs.pkt_cntr_disable, Some(false));
        let back = coalesce_decode(
            Chip::of(MacVersion::V46),
            Some(Speed::M1000),
            regs.cp01,
            regs.intrmit,
        )
        .unwrap();
        assert_eq!(
            back,
            Coalesce {
                tx_usecs: 50,
                tx_frames: 4,
                rx_usecs: 10,
                rx_frames: 8
            }
        );
        // Larger timeouts pick a coarser scale: 100 us > 15 * 5 us -> *8.
        let regs = coalesce_encode(
            Chip::of(MacVersion::V46),
            Some(Speed::M1000),
            Coalesce {
                tx_usecs: 100,
                ..Coalesce::default()
            },
        )
        .unwrap();
        assert_eq!(regs.cp01, 1);
        assert_eq!(regs.intrmit >> 12, 3); // 100 us / 40 us, rounded up
        // Zero everything: max_frames reads back as 1, PktCntrDisable set.
        let regs = coalesce_encode(Chip::of(MacVersion::V34), None, Coalesce::default()).unwrap();
        assert_eq!(regs.intrmit, 0);
        assert_eq!(regs.pkt_cntr_disable, Some(true));
        let back = coalesce_decode(Chip::of(MacVersion::V34), None, 0, 0).unwrap();
        assert_eq!((back.tx_frames, back.rx_frames), (1, 1));
        // Frames without a time limit is -EINVAL.
        assert_eq!(
            coalesce_encode(
                Chip::of(MacVersion::V46),
                None,
                Coalesce {
                    rx_frames: 8,
                    ..Coalesce::default()
                }
            ),
            Err(Invalid::Coalesce.into())
        );
        // Too long for any scale is -ERANGE: 8169 at gigabit maxes at 15 * 320 * 32 ns.
        assert!(
            coalesce_encode(
                Chip::of(MacVersion::V05),
                Some(Speed::M1000),
                Coalesce {
                    rx_usecs: 200,
                    ..Coalesce::default()
                }
            )
            .is_err()
        );
        assert_eq!(coalesce_decode(Chip::of(MacVersion::V63), None, 0, 0), None);
        assert_eq!(
            coalesce_encode(Chip::of(MacVersion::V63), None, Coalesce::default()),
            Err(Unsupported::Feature.into())
        );
        // PktCntrDisable only changes on 8168evl+ chips.
        let regs = coalesce_encode(Chip::of(MacVersion::V25), None, Coalesce::default()).unwrap();
        assert_eq!(regs.pkt_cntr_disable, None);
        assert_eq!(apply_coalesce_cp_cmd(0x2063, regs), 0x2060);
        assert_eq!(
            apply_coalesce_cp_cmd(
                0x2060,
                CoalesceRegs {
                    intrmit: 0,
                    cp01: 2,
                    pkt_cntr_disable: Some(true)
                }
            ),
            0x2060 | 2 | cpcmd::PKT_CNTR_DISABLE
        );
    }

    proptest! {
        /// Encoding then decoding gives back a setting the hardware honours:
        /// the decoded times are at least what was asked (rounded up to a
        /// unit) and the frame counts are rounded up to a multiple of 4.
        #[test]
        fn coalesce_roundtrip(tx_us in 0u32..600, tx_fr in 0u32..=60, rx_us in 0u32..600, rx_fr in 0u32..=60, v in 0usize..MacVersion::ALL.len(), s in 0u8..4) {
            let ver = Chip::of(MacVersion::ALL[v]);
            let speed = match s { 0 => None, 1 => Some(Speed::M10), 2 => Some(Speed::M100), _ => Some(Speed::M1000) };
            let c = Coalesce { tx_usecs: tx_us, tx_frames: tx_fr, rx_usecs: rx_us, rx_frames: rx_fr };
            match coalesce_encode(ver, speed, c) {
                Ok(regs) => {
                    let back = coalesce_decode(ver, speed, regs.cp01, regs.intrmit).unwrap();
                    prop_assert!(back.tx_usecs >= tx_us && back.rx_usecs >= rx_us);
                    let want_fr = |fr: u32| if fr <= 1 { None } else { Some(fr.div_ceil(4) * 4) };
                    if let Some(w) = want_fr(tx_fr) { prop_assert_eq!(back.tx_frames, w); }
                    if let Some(w) = want_fr(rx_fr) { prop_assert_eq!(back.rx_frames, w); }
                    prop_assert!(regs.cp01 < 4);
                }
                Err(e) => prop_assert!(matches!(e, Error::Invalid(Invalid::Coalesce) | Error::Unsupported(Unsupported::Feature))),
            }
        }
    }
}

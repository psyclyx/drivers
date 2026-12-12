//! The mode words `tg3_reset_hw()` computes and the MAC-side decisions
//! around them, as pure functions of the [`Chip`] and what the driver
//! detected: the DMA engine modes (`rdmac_mode`, `WDMAC_MODE`), the MAC
//! transmit/receive modes, `MAC_TX_LENGTHS`, the receive BD replenish
//! thresholds (`tg3_setup_rxbd_thresholds()`), the DMA read/write control
//! word (`tg3_test_dma()`'s computation), coalescing
//! (`tg3_init_coal()`), the multicast hash (`__tg3_set_rx_mode()`) and
//! the shadows Linux keeps of the registers it rewrites (`tp->mac_mode`,
//! `rx_mode`, `tx_mode`, ...).

use crate::chip::{Asic, Chip, ChipRevId, Class};
use crate::regs::{
    dma_rwctrl, grc_lcl, grc_mode, hostcc, mac_mode, rdmac, rx_mode, tx_lengths, tx_mode, wdmac,
};

/// What the driver learned about the function and its board at probe,
/// beyond the chip revision: the inputs of the mode words.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Bus {
    /// `TG3_FLAG_PCI_EXPRESS`.
    pub pcie: bool,
    /// `PCISTATE_BUS_SPEED_HIGH` (conventional PCI at 66 MHz).
    pub high_speed: bool,
    /// `TG3_FLAG_IS_5788` (from `GRC_MISC_CFG`'s board id on a 5705).
    pub is_5788: bool,
}

/// The register shadows Linux keeps in `struct tg3` and rewrites from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Modes {
    /// `tp->misc_host_ctrl`.
    pub misc_host_ctrl: u32,
    /// `tp->grc_mode`.
    pub grc_mode: u32,
    /// `tp->grc_local_ctrl`.
    pub grc_local_ctrl: u32,
    /// `tp->mac_mode`.
    pub mac_mode: u32,
    /// `tp->rx_mode`.
    pub rx_mode: u32,
    /// `tp->tx_mode`.
    pub tx_mode: u32,
    /// `tp->mi_mode`.
    pub mi_mode: u32,
    /// `tp->coalesce_mode`.
    pub coalesce_mode: u32,
    /// `tp->led_ctrl`.
    pub led_ctrl: u32,
    /// `tp->dma_rwctrl`.
    pub dma_rwctrl: u32,
}

/// `tg3_init_one()`'s `tp->misc_host_ctrl` before the revision bits:
/// interrupts masked, word swap, indirect access, `PCISTATE` writable.
pub const MISC_HOST_CTRL_INIT: u32 = crate::regs::misc_host_ctrl::MASK_PCI_INT
    | crate::regs::misc_host_ctrl::WORD_SWAP
    | crate::regs::misc_host_ctrl::INDIR_ACCESS
    | crate::regs::misc_host_ctrl::PCISTATE_RW;

/// `tg3_init_one()`'s `tp->grc_mode` on a little-endian host.
pub const GRC_MODE_INIT: u32 =
    grc_mode::WSWAP_DATA | grc_mode::BSWAP_DATA | grc_mode::WSWAP_NONFRM_DATA;

/// `tg3_get_invariants()`'s `tp->coalesce_mode`: 32-byte status blocks,
/// the statistics attention workaround, and with tagged status the
/// clear-ticks-on-BD modes.
#[must_use]
pub const fn coalesce_mode(chip: &Chip, tagged: bool) -> u32 {
    let mut c = hostcc::BYTE32;
    if chip.stats_attn {
        c |= hostcc::ATTN;
    }
    if tagged {
        c |= hostcc::CLRTICK_RXBD | hostcc::CLRTICK_TXBD;
    }
    c
}

/// `tg3_get_invariants()`'s `tp->grc_local_ctrl` for the parts this
/// driver brings up: interrupt on attention, auto SEEPROM, GPIO1 driven
/// high for EEPROM write protection, GPIO3 on the 5752, the UART select
/// on 5755/57765-class, and on the 5761 (device `0x1681`/`0x1688`) the
/// UART off and VMain kept on a NIC. `uart_sel_5762` is the bit the
/// bootcode left in `GRC_LOCAL_CTRL` on a 5762.
#[must_use]
pub const fn grc_local_ctrl(
    chip: &Chip,
    device: u16,
    eeprom_wp: bool,
    is_nic: bool,
    uart_sel_5762: u32,
) -> u32 {
    let mut v = grc_lcl::INT_ON_ATTN | grc_lcl::AUTO_SEEPROM;
    if chip.is(Asic::A5700) || eeprom_wp {
        v |= grc_lcl::GPIO_OE1 | grc_lcl::GPIO_OUTPUT1;
    } else if chip.is(Asic::A5752) {
        v |= grc_lcl::GPIO_OE3;
    }
    if chip.is(Asic::A5755) || chip.is(Asic::A57780) || chip.has(Class::CLASS_57765) {
        v |= grc_lcl::GPIO_UART_SEL;
    }
    if device == crate::quirks::dev::TIGON3_5761 || device == crate::quirks::dev::TIGON3_5761S {
        v |= grc_lcl::GPIO_UART_SEL;
        if is_nic {
            v |= grc_lcl::GPIO_OE0 | grc_lcl::GPIO_OUTPUT0;
        }
    }
    if chip.is(Asic::A5762) {
        v |= uart_sel_5762 & grc_lcl::GPIO_UART_SEL;
    }
    v
}

/// `tg3_test_dma()`'s `tp->dma_rwctrl` without the probe-time DMA test
/// (which only 5700/5701 run): on 57765 and later the cache-alignment
/// disable alone (`tg3_calc_dma_bndry()` with no boundary goal); on PCI
/// Express before it, the PCI commands and "DMA read watermark not used
/// on PCIE"; on conventional PCI the watermarks of the 5705/5750 or the
/// rest.
#[must_use]
pub const fn dma_rwctrl(chip: &Chip, bus: &Bus) -> u32 {
    let cmds = (0x7 << dma_rwctrl::PCI_WRITE_CMD_SHIFT) | (0x6 << dma_rwctrl::PCI_READ_CMD_SHIFT);
    if chip.has(Class::PLUS_57765) {
        return dma_rwctrl::DIS_CACHE_ALIGNMENT;
    }
    if bus.pcie {
        cmds | 0x0018_0000
    } else if chip.is(Asic::A5705) || chip.is(Asic::A5750) {
        cmds | 0x003f_0000
    } else {
        cmds | 0x003f_000f
    }
}

/// The `TG3PCI_DMA_RW_CTRL` value `tg3_reset_hw()` writes given the
/// current register: on 57765 and later keep the register without
/// `DIS_CACHE_ALIGNMENT` (and the read-request bits on 57765 A0), add
/// `TAGGED_STAT_WA` except on 57765-class/5717/5762, and or in
/// `tp->dma_rwctrl`; on 5784/5761 leave it; elsewhere write `dma_rwctrl`.
#[must_use]
pub const fn dma_rwctrl_at_reset(chip: &Chip, current: u32, dma_rwctrl: u32) -> Option<u32> {
    if chip.has(Class::PLUS_57765) {
        let mut v = current & !dma_rwctrl::DIS_CACHE_ALIGNMENT;
        if chip.rev.0 == ChipRevId::CHIPREV_ID_57765_A0.0 {
            v &= !dma_rwctrl::CRDRDR_RDMA_MRRS_MSK;
        }
        if !chip.has(Class::CLASS_57765) && !chip.is(Asic::A5717) && !chip.is(Asic::A5762) {
            v |= dma_rwctrl::TAGGED_STAT_WA;
        }
        Some(v | dma_rwctrl)
    } else if chip.is(Asic::A5784) || chip.is(Asic::A5761) {
        None
    } else {
        Some(dma_rwctrl)
    }
}

/// `tg3_reset_hw()`'s `rdmac_mode`. `current_h2bnc` is
/// `RDMAC_MODE_H2BNC_VLAN_DET` as the register holds it (kept on
/// 5720/5762).
#[must_use]
pub const fn rdmac_mode(chip: &Chip, bus: &Bus, mtu: u32, current_h2bnc: u32) -> u32 {
    let mut m = mode_enable(rdmac::ENABLES);
    let asic = chip.info.asic;
    if matches!(asic, Asic::A5717) {
        m |= rdmac::MULT_DMA_RD_DIS;
    }
    if matches!(asic, Asic::A5784 | Asic::A5785 | Asic::A57780) {
        m |= rdmac::BD_SBD_CRPT_ENAB | rdmac::MBUF_RBD_CRPT_ENAB | rdmac::MBUF_SBD_CRPT_ENAB;
    }
    if matches!(asic, Asic::A5705) && chip.rev.0 != ChipRevId::CHIPREV_ID_5705_A0.0 {
        // TSO_CAPABLE: on a 5705 only with its TSO firmware loaded (the
        // controller passes the chip with the run-time TSO decision).
        if chip.tso.capable() {
            m |= rdmac::FIFO_SIZE_128;
        } else if !bus.high_speed && !bus.is_5788 {
            m |= rdmac::FIFO_LONG_BURST;
        }
    }
    if bus.pcie {
        m |= rdmac::FIFO_LONG_BURST;
    }
    if matches!(asic, Asic::A57766) && mtu <= 1500 {
        m |= rdmac::JMB_2K_MMRR;
    }
    if chip.tso.is_hw() {
        m |= rdmac::IPV4_LSO_EN;
    }
    if chip.has(Class::PLUS_57765) || matches!(asic, Asic::A5785 | Asic::A57780) {
        m |= rdmac::IPV6_LSO_EN;
    }
    if matches!(asic, Asic::A5720 | Asic::A5762) {
        m |= current_h2bnc & rdmac::H2BNC_VLAN_DET;
    }
    m
}

const fn mode_enable(enables: u32) -> u32 {
    crate::regs::mode::ENABLE | enables
}

/// `tg3_reset_hw()`'s `WDMAC_MODE`.
#[must_use]
pub const fn wdmac_mode(chip: &Chip, bus: &Bus) -> u32 {
    let mut v = mode_enable(wdmac::ENABLES);
    let asic = chip.info.asic;
    if matches!(asic, Asic::A5705) && chip.rev.0 != ChipRevId::CHIPREV_ID_5705_A0.0 {
        let a1a2 = chip.rev.0 == ChipRevId::CHIPREV_ID_5705_A1.0
            || chip.rev.0 == ChipRevId::CHIPREV_ID_5705_A2.0;
        if chip.tso.capable() && a1a2 {
            // nothing
        } else if !bus.high_speed && !bus.is_5788 {
            v |= wdmac::RX_ACCEL;
        }
    }
    // "Enable host coalescing bug fix"
    if chip.has(Class::PLUS_5755) {
        v |= wdmac::STATUS_TAG_FIX;
    }
    if matches!(asic, Asic::A5785) {
        v |= wdmac::BURST_ALL_DATA;
    }
    v
}

/// `tg3_reset_hw()`'s `tp->tx_mode` (before flow control): enable, the
/// MBUF lockup fix on 5755+/5906, and on 5720/5762 the jumbo-length and
/// count-down bits kept from the register.
#[must_use]
pub const fn tx_mode(chip: &Chip, current: u32) -> u32 {
    let mut m = tx_mode::ENABLE;
    if chip.has(Class::PLUS_5755) || chip.is(Asic::A5906) {
        m |= tx_mode::MBUF_LOCKUP_FIX;
    }
    if chip.is(Asic::A5720) || chip.is(Asic::A5762) {
        let keep = tx_mode::JMB_FRM_LEN | tx_mode::CNT_DN_MODE;
        m = (m & !keep) | (current & keep);
    }
    m
}

/// `tg3_reset_hw()`'s `tp->rx_mode` (before flow control and promiscuity).
#[must_use]
pub const fn rx_mode(chip: &Chip) -> u32 {
    let mut m = rx_mode::ENABLE;
    if chip.has(Class::PLUS_5755) {
        m |= rx_mode::IPV6_CSUM_ENABLE;
    }
    if chip.is(Asic::A5762) {
        m |= rx_mode::IPV4_FRAG_FIX;
    }
    m
}

/// `MAC_TX_LENGTHS`: IPG/CRS and IPG of 2 and 6, a slot time of 32, or
/// 255 at gigabit half duplex (`tg3_setup_phy()`), keeping the 5720/5762
/// jumbo and count-down fields of `current`.
#[must_use]
pub const fn tx_lengths(chip: &Chip, current: u32, gig_half: bool) -> u32 {
    let mut v = (2 << tx_lengths::IPG_CRS_SHIFT) | (6 << tx_lengths::IPG_SHIFT);
    if chip.is(Asic::A5720) || chip.is(Asic::A5762) {
        v |= current & (tx_lengths::JMB_FRM_LEN_MSK | tx_lengths::CNT_DWN_VAL_MSK);
    }
    let slot = if gig_half { 0xff } else { 32 };
    v | (slot << tx_lengths::SLOT_TIME_SHIFT)
}

/// `tg3_setup_rxbd_thresholds()`: `(RCVBDI_STD_THRESH, STD_REPLENISH_LWM)`
/// for `rx_pending` posted buffers (`STD_REPLENISH_LWM` on 57765+ only).
#[must_use]
pub const fn rxbd_thresholds(chip: &Chip, rx_pending: u32) -> (u32, Option<u32>) {
    let bdcache = chip.info.std_bdcache;
    let nic = min(bdcache / 2, chip.rx_std_max_post());
    let host = max(rx_pending / 8, 1);
    let lwm = if chip.has(Class::PLUS_57765) {
        Some(bdcache)
    } else {
        None
    };
    (min(nic, host), lwm)
}

/// `tg3_setup_rxbd_thresholds()`'s jumbo half: `(RCVBDI_JUMBO_THRESH,
/// JMB_REPLENISH_LWM)` for `rx_jumbo_pending` (`None` on a part with no
/// jumbo ring: not jumbo-capable, or the 5780 class).
#[must_use]
pub const fn rxbd_jumbo_thresholds(
    chip: &Chip,
    rx_jumbo_pending: u32,
) -> Option<(u32, Option<u32>)> {
    if !chip.jumbo_capable || chip.has(Class::CLASS_5780) {
        return None;
    }
    // TG3_SRAM_RX_JMB_BDCACHE_SIZE_5700
    let bdcache = 64;
    let host = max(rx_jumbo_pending / 8, 1);
    let lwm = if chip.has(Class::PLUS_57765) {
        Some(bdcache)
    } else {
        None
    };
    Some((min(bdcache / 2, host), lwm))
}

const fn min(a: u32, b: u32) -> u32 {
    if a < b { a } else { b }
}
const fn max(a: u32, b: u32) -> u32 {
    if a > b { a } else { b }
}

/// `__tg3_set_rx_mode()`'s multicast hash: the low 7 bits of the inverted
/// little-endian CRC-32 of each address pick one of 128 filter bits.
#[must_use]
pub fn mc_hash<'a>(addrs: impl IntoIterator<Item = &'a [u8; 6]>) -> [u32; 4] {
    let mut f = [0u32; 4];
    for a in addrs {
        // linux: calc_crc() = ~crc32(~0, buf, len); bit = ~crc & 0x7f
        let crc = !eth::crc::crc32_le(!0, a);
        let bit = !crc & 0x7f;
        f[((bit & 0x60) >> 5) as usize] |= 1 << (bit & 0x1f);
    }
    f
}

/// `struct ethtool_coalesce` as the chip uses it (`tg3_init_coal()`,
/// `__tg3_set_coalesce()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Coalesce {
    /// `rx_coalesce_usecs` (`HOSTCC_RXCOL_TICKS`).
    pub rx_usecs: u32,
    /// `tx_coalesce_usecs` (`HOSTCC_TXCOL_TICKS`).
    pub tx_usecs: u32,
    /// `rx_max_coalesced_frames` (`HOSTCC_RXMAX_FRAMES`).
    pub rx_frames: u32,
    /// `tx_max_coalesced_frames` (`HOSTCC_TXMAX_FRAMES`).
    pub tx_frames: u32,
    /// `rx_max_coalesced_frames_irq` (`HOSTCC_RXCOAL_MAXF_INT`).
    pub rx_frames_irq: u32,
    /// `tx_max_coalesced_frames_irq` (`HOSTCC_TXCOAL_MAXF_INT`).
    pub tx_frames_irq: u32,
    /// `rx_coalesce_usecs_irq` (`HOSTCC_RXCOAL_TICK_INT`, parts before the 5705).
    pub rx_usecs_irq: u32,
    /// `tx_coalesce_usecs_irq` (`HOSTCC_TXCOAL_TICK_INT`, parts before the 5705).
    pub tx_usecs_irq: u32,
    /// `stats_block_coalesce_usecs` (`HOSTCC_STAT_COAL_TICKS`, parts before
    /// the 5705: how often the statistics block is DMAed while the link is up).
    pub stats_usecs: u32,
}

impl Coalesce {
    /// `tg3_init_coal()`: `LOW_*` ticks and frames, the `_CLRTCKS` ticks
    /// when the clear-ticks modes are on (tagged status); the interrupt
    /// ticks and statistics period only parts before the 5705 use.
    #[must_use]
    pub const fn linux(clrticks: bool) -> Self {
        Self {
            rx_usecs: if clrticks { 0x14 } else { 0x32 },
            tx_usecs: if clrticks { 0x48 } else { 0x96 },
            rx_frames: 0x05,
            tx_frames: 0x35,
            rx_frames_irq: 0x05,
            tx_frames_irq: 0x05,
            rx_usecs_irq: if clrticks { 0x14 } else { 0x19 },
            tx_usecs_irq: if clrticks { 0x14 } else { 0x19 },
            stats_usecs: 0x000f_4240,
        }
    }
    /// `tg3_set_coalesce()`'s ranges (`MAX_RXCOL_TICKS` .. `MAX_TXCOAL_MAXF_INT`).
    #[must_use]
    pub const fn valid(&self) -> bool {
        self.rx_usecs <= 0x3ff
            && self.tx_usecs <= 0x3ff
            && self.rx_frames <= 0xff
            && self.tx_frames <= 0xff
            && self.rx_frames_irq <= 0xff
            && self.tx_frames_irq <= 0xff
            && self.rx_usecs_irq <= 0x3ff
            && self.tx_usecs_irq <= 0x3ff
            && (self.stats_usecs == 0
                || (self.stats_usecs >= 0x64 && self.stats_usecs <= 0xd693_d400))
            && !(self.rx_usecs == 0 && self.rx_frames == 0)
            && !(self.tx_usecs == 0 && self.tx_frames == 0)
    }
}

/// The base `MAC_MODE` `tg3_reset_hw()` enables: statistics, the three DMA
/// engines, and the APE's transmit/receive when it is enabled.
#[must_use]
pub const fn mac_mode_enables(ape: bool) -> u32 {
    let mut m = mac_mode::TXSTAT_ENABLE
        | mac_mode::RXSTAT_ENABLE
        | mac_mode::TDE_ENABLE
        | mac_mode::RDE_ENABLE
        | mac_mode::FHDE_ENABLE;
    if ape {
        m |= mac_mode::APE_TX_EN | mac_mode::APE_RX_EN;
    }
    m
}

/// `tg3_reset_hw()`'s `tp->grc_mode` for the host send rings: host send
/// BDs, no NIC send rings, no transmit pseudo-header checksum.
#[must_use]
pub const fn grc_mode_rings(grc: u32) -> u32 {
    (grc & !(grc_mode::HOST_SENDBDS
        | grc_mode::NIC_SEND_RINGS_4X
        | grc_mode::NO_TX_PHDR_CSUM
        | grc_mode::NO_RX_PHDR_CSUM))
        | grc_mode::HOST_SENDBDS
        | grc_mode::NO_TX_PHDR_CSUM
}

/// `tg3_get_invariants()`: the `GRC_MODE` swap bits kept from the
/// register (5720/5762 keep the B2HRX/HTX2B setup the bootcode chose).
#[must_use]
pub const fn grc_mode_keep(chip: &Chip, current: u32) -> u32 {
    if chip.is(Asic::A5720) || chip.is(Asic::A5762) {
        current
            & (grc_mode::BYTE_SWAP_B2HRX_DATA
                | grc_mode::WORD_SWAP_B2HRX_DATA
                | grc_mode::B2HRX_ENABLE
                | grc_mode::HTX2B_ENABLE
                | grc_mode::HOST_STACKUP)
    } else {
        current & grc_mode::HOST_STACKUP
    }
}

/// The receive rules `tg3_reset_hw()` clears: 8 on 5705+ (16 on the
/// 5780 class), 4 fewer with ASF, of which rules 2 and 3 are left alone.
#[must_use]
pub const fn rcv_rules_to_clear(chip: &Chip, asf: bool) -> u32 {
    let mut limit = if chip.has(Class::PLUS_5705) && !chip.has(Class::CLASS_5780) {
        8
    } else {
        16
    };
    if asf {
        limit -= 4;
    }
    limit
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::{Chip, ChipRevId, info};

    fn c5720() -> Chip {
        Chip::of(ChipRevId(0x0572_0100), info(Asic::A5720))
    }

    #[test]
    fn mode_words() {
        let c = c5720();
        let bus = Bus {
            pcie: true,
            ..Bus::default()
        };
        let r = rdmac_mode(&c, &bus, 1500, rdmac::H2BNC_VLAN_DET);
        assert_eq!(
            r,
            0x2 | 0x3fc
                | rdmac::FIFO_LONG_BURST
                | rdmac::IPV4_LSO_EN
                | rdmac::IPV6_LSO_EN
                | rdmac::H2BNC_VLAN_DET
        );
        assert_eq!(wdmac_mode(&c, &bus), 0x2 | 0x3fc | wdmac::STATUS_TAG_FIX);
        assert_eq!(
            tx_mode(&c, tx_mode::CNT_DN_MODE | 1),
            tx_mode::ENABLE | tx_mode::MBUF_LOCKUP_FIX | tx_mode::CNT_DN_MODE
        );
        assert_eq!(rx_mode(&c), rx_mode::ENABLE | rx_mode::IPV6_CSUM_ENABLE);
        assert_eq!(dma_rwctrl(&c, &bus), dma_rwctrl::DIS_CACHE_ALIGNMENT);
        assert_eq!(rxbd_thresholds(&c, 200), (25, Some(128)));
        assert_eq!(tx_lengths(&c, 0, false), 0x2620);
        assert_eq!(tx_lengths(&c, 0, true), 0x26ff);
        assert_eq!(rcv_rules_to_clear(&c, false), 8);
        assert_eq!(rcv_rules_to_clear(&c, true), 4);
        let c5751 = Chip::of(ChipRevId(0x4201), info(Asic::A5750));
        assert_eq!(rxbd_thresholds(&c5751, 200), (8, None));
        assert_eq!(dma_rwctrl(&c5751, &Bus::default()), 0x763f_0000);
        assert_eq!(dma_rwctrl(&c5751, &bus), 0x7618_0000);
    }

    /// The 5705's DMA modes follow `TSO_CAPABLE` (its TSO firmware).
    #[test]
    fn the_5705_modes_follow_firmware_tso() {
        let bus = Bus::default();
        let a1 = Chip::of(ChipRevId::CHIPREV_ID_5705_A1, info(Asic::A5705));
        assert_eq!(a1.tso, crate::chip::Tso::Firmware { a5705: true });
        let off = Chip {
            tso: crate::chip::Tso::None,
            ..a1
        };
        assert_ne!(rdmac_mode(&a1, &bus, 1500, 0) & rdmac::FIFO_SIZE_128, 0);
        assert_eq!(rdmac_mode(&a1, &bus, 1500, 0) & rdmac::IPV4_LSO_EN, 0);
        assert_ne!(rdmac_mode(&off, &bus, 1500, 0) & rdmac::FIFO_LONG_BURST, 0);
        assert_eq!(wdmac_mode(&a1, &bus) & wdmac::RX_ACCEL, 0);
        assert_ne!(wdmac_mode(&off, &bus) & wdmac::RX_ACCEL, 0);
    }

    #[test]
    fn mc_hash_matches_linux() {
        // The all-hosts group 01:00:5e:00:00:01: crc32_le(~0) = 0xff7a4c7f
        // per lib/crc32; ~~crc & 0x7f is the filter bit.
        let a = [0x01, 0x00, 0x5e, 0x00, 0x00, 0x01];
        let f = mc_hash([&a]);
        assert_eq!(f.iter().map(|w| w.count_ones()).sum::<u32>(), 1);
        let crc = eth::crc::crc32_le(!0, &a);
        let bit = crc & 0x7f;
        assert_eq!(f[(bit >> 5) as usize], 1 << (bit & 0x1f));
    }

    #[test]
    fn coalesce_defaults() {
        assert!(Coalesce::linux(true).valid());
        assert!(
            !Coalesce {
                rx_usecs: 0,
                rx_frames: 0,
                ..Coalesce::linux(false)
            }
            .valid()
        );
    }
}

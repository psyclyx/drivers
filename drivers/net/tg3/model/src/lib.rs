//! # halos-tg3-model
//!
//! A software Broadcom Tigon3 (the variants of [`Chip`]: among them a BCM5720 (`14e4:165f`, `ASIC_REV_5720`, revision
//! from `TG3PCI_GEN2_PRODID_ASICREV`), BCM5761 (`14e4:1681`, revision from
//! `TG3PCI_PRODID_ASICREV`, the legacy APE lock registers) and BCM5751
//! (`14e4:1677`, `ASIC_REV_5750`, revision in `MISC_HOST_CTRL`))
//! implementing [`sim::Device`], for exercising `halos-tg3` against
//! something that behaves like the silicon. QEMU emulates no Tigon3.
//!
//! What it does, from `tg3.h`'s register descriptions and the protocol
//! `tg3.c` speaks:
//!
//! * configuration space (with a PCI Express capability placed where the
//!   chip has none of its own registers) mirrored in BAR0's first 256
//!   bytes, the revision read-only in `MISC_HOST_CTRL`;
//! * NIC SRAM behind the memory window, with the bootcode's configuration
//!   (`NIC_SRAM_DATA_SIG`/`_CFG`/`_PHY_ID`, the MAC mailbox) and the
//!   bootcode handshake: a core-clock reset (`GRC_MISC_CFG_CORECLK_RESET`)
//!   resets the blocks and, after [`ModelConfig::boot_latency`], the
//!   bootcode writes `~MAGIC1` to the firmware mailbox;
//! * the block `*_MODE` registers (an enable reads back as written), the
//!   buffer manager, host coalescing;
//! * MDIO (`MAC_MI_COM`, busy for [`ModelConfig::mdio_latency`]) to a
//!   Broadcom copper PHY: clause-22 registers, `BMCR_RESET`, timed
//!   autonegotiation against a link partner, `AUX_STAT` speed, the
//!   `AUX_CTRL` shadows, the DSP and clause-45 (EEE) ports;
//! * NVRAM: the software arbitration, the access enable, `NVRAM_CMD`
//!   reads of an image holding the bootcode magic, its size word and the
//!   MAC address;
//! * the APE (BAR2, at [`APE_BASE`] in this model's window): request/grant
//!   locks, the shared-memory signature, events cleared on the doorbell;
//! * the host send ring: a producer mailbox write makes the chip fetch BDs
//!   (from the send ring control block in NIC SRAM) to the producer,
//!   gather frames to `TXD_FLAG_END`, record them ([`TxFrame`]) and
//!   advance the status block's `tx_consumer`;
//! * receive ([`Tg3Model::inject_frame`]): the MAC filter (station
//!   address, broadcast, the multicast hash, promiscuous), VLAN stripping,
//!   the standard ring BD at its consumer, the frame and FCS into the
//!   buffer, the return BD (length, flags, checksum, opaque cookie) at the
//!   return ring producer, the status block's indices;
//! * the status block with tags, and the tagged interrupt protocol (the
//!   interrupt mailbox masks with 1 and unmasks with `tag << 24`,
//!   interrupting while the chip's tag differs), `HOSTCC_MODE_NOW`,
//!   `PCISTATE_INT_NOT_ACTIVE`;
//! * the MAC statistics registers (clear on read);
//! * link changes ([`Tg3Model::set_link`]) raising `SD_STATUS_LINK_CHG`;
//! * external PHYs on the 5785/57780 ([`ModelConfig::ext_phy`]): the generic
//!   clause-22 registers, the Broadcom shadow (`0x1c`) and expansion
//!   registers, a FET's shadow bank;
//! * the on-chip CPUs: halt, start address, scratch memory through the
//!   indirect register window, and a check that the started CPU finds the
//!   expected image ([`ModelConfig::firmware`], [`synthetic_firmware`]);
//! * device faults ([`Fault`]) and [`Tg3Model::vanish`].
//!
//! BDs and the status block are encoded and decoded with `tg3::wire`;
//! the behaviour is written here independently.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::BTreeMap;
use std::time::Duration;

use eth::mii::{
    ADVERTISE_10FULL, ADVERTISE_100FULL, ADVERTISE_100HALF, ADVERTISE_1000FULL, ADVERTISE_1000HALF,
    ADVERTISE_1000XFULL, ADVERTISE_1000XHALF, ADVERTISE_1000XPAUSE, ADVERTISE_ALL, ADVERTISE_CSMA,
    ADVERTISE_PAUSE_CAP, BMCR_ANENABLE, BMCR_ANRESTART, BMCR_FULLDPLX, BMCR_LOOPBACK, BMCR_PDOWN,
    BMCR_RESET, BMCR_SPEED100, BMCR_SPEED1000, BMSR_ANEGCOMPLETE, BMSR_LSTATUS, LPA_1000FULL,
    LPA_1000HALF, LPA_1000XFULL, LPA_1000XPAUSE, LPA_LPACK, LPA_PAUSE_CAP, MII_ADVERTISE, MII_BMCR,
    MII_BMSR, MII_CTRL1000, MII_LPA, MII_PHYSID1, MII_PHYSID2, MII_STAT1000,
};
use hw::{BusAddr, Instant, PciConfig};
use sim::{Ctx, Device, Presence, Sim, Width};
use tg3::phy::id as phy_id;
use tg3::phy::reg::{
    MII_TG3_AUX_CTRL, MII_TG3_AUX_STAT, MII_TG3_AUXCTL_MISC_WREN, MII_TG3_DSP_ADDRESS,
    MII_TG3_DSP_CONTROL, MII_TG3_DSP_RW_PORT, MII_TG3_ISTAT, MII_TG3_MMD_ADDRESS, MII_TG3_MMD_CTRL,
    MII_TG3_MMD_CTRL_DATA_NOINC,
};
use tg3::regs::{self, bdinfo, sram};
use tg3::wire::rx::{self as wrx, RXD_SIZE, RetBd};
use tg3::wire::status::{SD_STATUS_ERROR, SD_STATUS_LINK_CHG, SD_STATUS_UPDATED, Status};
use tg3::wire::tx::{TXD_SIZE, TxBd, flag as txflag};

/// Bytes of BAR0 modelled (registers and the SRAM window).
pub const BAR0_SIZE: usize = 0x10000;
/// Where this model answers for BAR2 (the APE): hand the driver
/// `hw::mmio::Window::new(sim.mmio(), APE_BASE)`.
pub const APE_BASE: usize = 0x10000;
/// Bytes of the APE window.
pub const APE_SIZE: usize = 0x10000;
/// Bytes of NIC SRAM modelled.
pub const SRAM_SIZE: u32 = 0x20000;

/// Which chip the model is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chip {
    /// BCM5720 A0 (`0x05720000` in `TG3PCI_GEN2_PRODID_ASICREV`): 5717-class,
    /// 57765-plus, HW TSO 3, 2048/1024/4096-entry rings, a BCM5720C PHY
    /// (or with [`ModelConfig::serdes`] a BCM5718S 1000BASE-X PHY at
    /// address 8).
    Bcm5720,
    /// BCM5761 B0 (`0x5761100` in `TG3PCI_PRODID_ASICREV`): 5755-plus,
    /// HW TSO 2, the legacy APE lock registers, a BCM5761 PHY.
    Bcm5761,
    /// BCM5751 (`ASIC_REV_5750`, revision `0x4201` in `MISC_HOST_CTRL`):
    /// HW TSO 1 with the TSO bug, the 8-buffer standard-ring erratum, a
    /// BCM5750 PHY.
    Bcm5751,
    /// BCM5701 B5 (`0x0105`): PCI-X, a serial EEPROM, the jumbo ring, the
    /// statistics block DMA, a BCM5701 PHY; "back to back register writes"
    /// are lost unless read back, and in PCI-X mode the BAR0 window onto
    /// NIC SRAM does not work (`TG3_FLAG_SRAM_USE_CONFIG`).
    Bcm5701,
    /// BCM5703 A2 (`0x1002`) on a fiber board: a TBI SerDes the driver
    /// autonegotiates in software (`tg3_fiber_aneg_smachine()`).
    Bcm5703S,
    /// BCM5704 B0 (`0x2100`): PCI-X, dual MAC, a BCM5704 copper PHY with
    /// the DSP test-pattern reset.
    Bcm5704,
    /// BCM5704S A3 (`0x2003`): a TBI SerDes with hardware autonegotiation
    /// (`SG_DIG_CTRL`/`SG_DIG_STATUS`).
    Bcm5704S,
    /// BCM5714S A3 (`0x9003`): the 5780 class (PCI-X, 40-bit DMA), an MII
    /// SerDes PHY (BCM5714), the link in `MAC_TX_STATUS`.
    Bcm5714S,
    /// BCM5906 A1 (`0xc001`): the VCPU (`VCPU_STATUS`), mailboxes behind
    /// `GRCMBOX_BASE`, a 10/100 FET PHY.
    Bcm5906,
    /// BCM5701 A0 (`0x0000`): a 5701 that runs only with the fix firmware
    /// ([`ModelConfig::firmware`]) loaded into both CPUs and the RX CPU
    /// started; until then it neither sends nor receives.
    Bcm5701A0,
    /// BCM5705 A3 (`0x3003`) on conventional PCI: firmware TSO on the RX
    /// CPU, from the start of the MBUF pool in NIC SRAM.
    Bcm5705,
    /// BCM5785 A0 (`0x05785000` in `TG3PCI_PRODID_ASICREV`, no PCI Express
    /// capability): an external PHY on MDIO ([`ModelConfig::ext_phy`],
    /// clause-22 id) and the RGMII/MII interface registers.
    Bcm5785,
    /// BCM57780 A1 (`0x57780001` in `TG3PCI_PRODID_ASICREV`): PCI Express,
    /// its BCM57780 PHY driven through phylib.
    Bcm57780,
}

/// What kind of PHY the chip carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyKind {
    /// A Broadcom gigabit copper PHY.
    Copper,
    /// A 10/100 FET (`TG3_PHYFLG_IS_FET`).
    Fet,
    /// A 1000BASE-X PHY on MDIO (`TG3_PHYFLG_MII_SERDES`).
    MiiSerdes,
    /// The MAC's own TBI SerDes (`TG3_PHYFLG_PHY_SERDES`); MDIO reaches a
    /// PHY with no known id.
    Tbi,
}

impl Chip {
    /// The PCI device id.
    #[must_use]
    pub const fn device_id(self) -> u16 {
        match self {
            Chip::Bcm5720 => 0x165f,
            Chip::Bcm5761 => 0x1681,
            Chip::Bcm5751 => 0x1677,
            Chip::Bcm5701 | Chip::Bcm5701A0 => 0x1645,
            Chip::Bcm5703S => 0x1647,
            Chip::Bcm5704 => 0x1648,
            Chip::Bcm5704S => 0x16a8,
            Chip::Bcm5714S => 0x1669,
            Chip::Bcm5906 => 0x1712,
            Chip::Bcm5705 => 0x1653,
            Chip::Bcm5785 => 0x1699,
            Chip::Bcm57780 => 0x1692,
        }
    }
    /// `MISC_HOST_CTRL` bits 31:16.
    const fn misc_rev(self) -> u32 {
        match self {
            Chip::Bcm5720 | Chip::Bcm5761 | Chip::Bcm5785 | Chip::Bcm57780 => 0xf000,
            Chip::Bcm5751 => 0x4201,
            Chip::Bcm5701 => 0x0105,
            Chip::Bcm5703S => 0x1002,
            Chip::Bcm5704 => 0x2100,
            Chip::Bcm5704S => 0x2003,
            Chip::Bcm5714S => 0x9003,
            Chip::Bcm5906 => 0xc001,
            Chip::Bcm5701A0 => 0x0000,
            Chip::Bcm5705 => 0x3003,
        }
    }
    /// The product-id register and its value.
    const fn prodid(self) -> Option<(usize, u32)> {
        match self {
            Chip::Bcm5720 => Some((0xf4, 0x0572_0000)),
            Chip::Bcm5761 => Some((0xbc, 0x0576_1100)),
            Chip::Bcm5785 => Some((0xbc, 0x0578_5000)),
            Chip::Bcm57780 => Some((0xbc, 0x5778_0001)),
            _ => None,
        }
    }
    /// PCI Express (else PCI-X).
    #[must_use]
    pub const fn pcie(self) -> bool {
        matches!(
            self,
            Chip::Bcm5720 | Chip::Bcm5761 | Chip::Bcm5751 | Chip::Bcm5906 | Chip::Bcm57780
        )
    }
    /// A part before the 5705 (`!TG3_FLAG_5705_PLUS`).
    #[must_use]
    pub const fn pre_5705(self) -> bool {
        matches!(
            self,
            Chip::Bcm5701 | Chip::Bcm5703S | Chip::Bcm5704 | Chip::Bcm5704S | Chip::Bcm5701A0
        )
    }
    /// A 5701 (A0 or B5).
    const fn is_5701(self) -> bool {
        matches!(self, Chip::Bcm5701 | Chip::Bcm5701A0)
    }
    /// A phylib part: the PHY is [`ModelConfig::ext_phy`].
    #[must_use]
    pub const fn ext_phy(self) -> bool {
        matches!(self, Chip::Bcm5785 | Chip::Bcm57780)
    }
    /// Where the PCI Express or PCI-X capability sits (clear of the chip's
    /// own configuration registers).
    const fn pcie_cap(self) -> usize {
        match self {
            Chip::Bcm5720 => 0xac,
            _ => 0xd0,
        }
    }
    /// The PHY id (`tg3`'s composition); 0 for a TBI port.
    #[must_use]
    pub const fn phy_id(self) -> u32 {
        match self {
            Chip::Bcm5720 => phy_id::BCM5720C,
            Chip::Bcm5761 => phy_id::BCM5761,
            Chip::Bcm5751 => phy_id::BCM5750,
            Chip::Bcm5701 | Chip::Bcm5701A0 => phy_id::BCM5701,
            Chip::Bcm5704 => phy_id::BCM5704,
            // TBI ports; the phylib parts' PHY is ModelConfig::ext_phy.
            Chip::Bcm5703S | Chip::Bcm5704S | Chip::Bcm5785 | Chip::Bcm57780 => 0,
            Chip::Bcm5714S => phy_id::BCM5714,
            Chip::Bcm5906 => phy_id::BCM5906,
            Chip::Bcm5705 => phy_id::BCM5705,
        }
    }
    /// The PHY.
    #[must_use]
    pub const fn phy_kind(self) -> PhyKind {
        match self {
            Chip::Bcm5703S | Chip::Bcm5704S => PhyKind::Tbi,
            Chip::Bcm5714S => PhyKind::MiiSerdes,
            Chip::Bcm5906 => PhyKind::Fet,
            _ => PhyKind::Copper,
        }
    }
    /// The NVRAM strap in `NVRAM_CFG1` (0: a bare serial EEPROM).
    const fn nvram_cfg1(self) -> u32 {
        match self {
            // FLASH_5720VENDOR_A_ST_M45PE20, 256-byte pages.
            Chip::Bcm5720 => 0x02c0_0002,
            // FLASH_5761VENDOR_ST_A_M45PE20.
            Chip::Bcm5761 => 0x0200_0001 | 0x1,
            // FLASH_VENDOR_ST with the flash interface on.
            Chip::Bcm5751 | Chip::Bcm5714S | Chip::Bcm5705 => 0x0300_0001 | 0x1,
            // FLASH_5752VENDOR_ST_M45PE40 (the 5787 and 57780 decoders).
            Chip::Bcm5785 | Chip::Bcm57780 => 0x0240_0001,
            Chip::Bcm5701 | Chip::Bcm5701A0 => 0,
            // The flash interface on (an Atmel AT45DB0x1B, as Linux assumes
            // before the 5750), or the 5906's fixed part.
            _ => 0x1,
        }
    }
    /// Linux translates NVRAM addresses for the Atmel AT45DB0x1B's
    /// 264-byte pages on these parts.
    const fn atmel_pages(self) -> bool {
        matches!(self, Chip::Bcm5703S | Chip::Bcm5704 | Chip::Bcm5704S)
    }
    /// The receive return ring size the chip uses.
    const fn ret_ring(self) -> u32 {
        match self {
            Chip::Bcm5720 => 4096,
            c if c.pre_5705() => 1024,
            _ => 512,
        }
    }
    /// The standard ring size.
    const fn std_ring(self) -> u32 {
        match self {
            Chip::Bcm5720 => 2048,
            _ => 512,
        }
    }
    /// The jumbo ring size (0: none).
    const fn jumbo_ring(self) -> u32 {
        match self {
            Chip::Bcm5720 => 1024,
            c if c.pre_5705() => 256,
            _ => 0,
        }
    }
    /// The 5906: mailboxes at `GRCMBOX_BASE`, the VCPU.
    const fn vcpu(self) -> bool {
        matches!(self, Chip::Bcm5906)
    }
}

/// A stand-in for Broadcom's image of `need` (never the real one): the
/// `tg3_firmware_hdr` Linux's files carry (`base_addr` 0x08000000, the
/// 5705's 0x08010000), `words` payload words of a recognisable pattern,
/// and a `len` with some bss past them.
#[must_use]
pub fn synthetic_firmware(need: tg3::wire::fw::Need, words: u32) -> Vec<u8> {
    let base_addr = match need {
        tg3::wire::fw::Need::Tso5705 => 0x0801_0000,
        _ => 0x0800_0000,
    };
    let mut v = tg3::wire::fw::Header {
        version: 0x0001_0001,
        base_addr,
        len: words * 4 + 0x100,
    }
    .encode()
    .to_vec();
    for i in 0..words {
        v.extend_from_slice(&(0x2700_0000 ^ i.wrapping_mul(0x9e37_79b9)).to_be_bytes());
    }
    v
}

/// `tg3`'s PHY id back into `MII_PHYSID1`/`MII_PHYSID2`.
#[must_use]
pub const fn physid(id: u32) -> (u16, u16) {
    let id1 = ((id >> 10) & 0xffff) as u16;
    let id2 = (((id >> 16) & 0xfc00) | (id & 0x3ff)) as u16;
    (id1, id2)
}

/// Static model properties and timing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The chip.
    pub chip: Chip,
    /// The station address in NVRAM.
    pub mac: [u8; 6],
    /// Also put the address in the NIC SRAM mailbox (signature `0x484b`).
    pub mac_in_sram: bool,
    /// The bootcode enables the APE (`NIC_SRAM_DATA_CFG_APE_ENABLE`); the
    /// driver then needs the APE window.
    pub ape: bool,
    /// The bootcode runs ASF management firmware.
    pub asf: bool,
    /// The board is an add-in card (no `NIC_SRAM_DATA_CFG_EEPROM_WP`).
    pub is_nic: bool,
    /// A link partner is connected at start.
    pub link_up: bool,
    /// The partner advertises EEE.
    pub partner_eee: bool,
    /// A BCM5720 fiber port: a 1000BASE-X PHY at address 8
    /// (`SG_DIG_IS_SERDES`), the bootcode saying fiber.
    pub serdes: bool,
    /// A PCI-X part runs in PCI-X mode (`PCISTATE_CONV_PCI_MODE` clear).
    pub pcix_mode: bool,
    /// Time from a core-clock reset to the bootcode's `~MAGIC1`.
    pub boot_latency: Duration,
    /// Time `MI_COM_BUSY` stays set.
    pub mdio_latency: Duration,
    /// Time autonegotiation takes after `BMCR_ANRESTART`.
    pub autoneg_latency: Duration,
    /// Time `BMCR_RESET` stays set.
    pub phy_reset_latency: Duration,
    /// The external PHY of a 5785/57780 (clause-22 `PHYSID1 << 16 |
    /// PHYSID2`); `None`: a BCM50610M on the 5785, the BCM57780 on the 57780.
    pub ext_phy: Option<u32>,
    /// `NIC_SRAM_DATA_CFG_4` (the 5785's RGMII straps).
    pub cfg4: u32,
    /// The firmware image the chip expects to find in its CPU scratch
    /// when the driver starts the CPU (the 5701 A0 fix, the 5703/5704/5705
    /// TSO firmware; [`synthetic_firmware`]). The model runs it only if
    /// every word is where `tg3_load_firmware_cpu()` puts it.
    pub firmware: Option<Vec<u8>>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            chip: Chip::Bcm5720,
            mac: [0x00, 0x10, 0x18, 0xab, 0xcd, 0x01],
            mac_in_sram: false,
            ape: false,
            asf: false,
            is_nic: true,
            link_up: true,
            partner_eee: false,
            serdes: false,
            pcix_mode: true,
            boot_latency: Duration::from_millis(5),
            mdio_latency: Duration::from_micros(15),
            autoneg_latency: Duration::from_millis(300),
            phy_reset_latency: Duration::from_micros(30),
            ext_phy: None,
            cfg4: 0,
            firmware: None,
        }
    }
}

/// Something the device does wrong. Sticky until [`Tg3Model::clear_faults`]
/// unless noted.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The bootcode never answers the firmware mailbox.
    NoBootcode,
    /// `MI_COM_BUSY` never clears.
    MdioStuck,
    /// The NVRAM arbitration is never granted.
    NvramLockStuck,
    /// The APE holds every lock.
    ApeLockHeld,
    /// `BUFMGR_MODE_ENABLE` never sets.
    BufmgrStuck,
    /// The receive BD initiator never stops (`RCVBDI_MODE_ENABLE` stays set).
    StopBlockStuck,
    /// The next received frame has a CRC error (once).
    RxCrcError,
    /// Raise `SD_STATUS_ERROR` with a DMA status error now (once).
    DmaError,
}

impl Fault {
    const fn once(self) -> bool {
        matches!(self, Fault::RxCrcError | Fault::DmaError)
    }
}

/// A frame the transmit engine sent.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TxFrame {
    /// The bytes, all BDs concatenated.
    pub bytes: Vec<u8>,
    /// The first BD's flags.
    pub flags: u16,
    /// The first BD's MSS word.
    pub mss: u16,
    /// The first BD's VLAN tag.
    pub vlan: u16,
    /// BDs the frame used.
    pub bds: u32,
}

/// The Broadcom copper PHY.
#[derive(Debug, Clone)]
struct PhyModel {
    id: u32,
    kind: PhyKind,
    /// `MII_TG3_DSP_CONTROL` as last written (the DSP macro).
    dsp_ctrl: u16,
    /// The test pattern each of the four channels holds.
    pattern: [Vec<u16>; 4],
    /// The next pattern word a read returns.
    pat_rd: usize,
    regs: BTreeMap<u8, u16>,
    aux_shadow: [u16; 8],
    aux_read_sel: usize,
    dsp: BTreeMap<u16, u16>,
    dsp_addr: u16,
    mmd_devad: u16,
    mmd_addr: u16,
    mmd_data_mode: bool,
    cl45: BTreeMap<(u16, u16), u16>,
    partner: bool,
    partner_eee: bool,
    reset_until: Option<Instant>,
    aneg_at: Option<Instant>,
    aneg_done: bool,
    istat: u16,
    /// The `0x1c` shadow registers (`MII_BCM54XX_SHD`): written with
    /// `MII_BCM54XX_SHD_WRITE`, selected without it.
    shadow: [u16; 32],
    shadow_sel: usize,
    /// A FET's shadow bank (registers `0x10..=0x1e` while
    /// `MII_BRCM_FET_BT_SRE` is set in register `0x1f`).
    fet_shadow: BTreeMap<u8, u16>,
}

const BMCR_DEFAULT: u16 = BMCR_ANENABLE | BMCR_FULLDPLX | BMCR_SPEED1000;

impl PhyModel {
    fn new(id: u32, kind: PhyKind, partner: bool, partner_eee: bool) -> Self {
        let mut p = Self {
            id,
            kind,
            dsp_ctrl: 0,
            pattern: Default::default(),
            pat_rd: 0,
            regs: BTreeMap::new(),
            aux_shadow: [0; 8],
            aux_read_sel: 0,
            dsp: BTreeMap::new(),
            dsp_addr: 0,
            mmd_devad: 0,
            mmd_addr: 0,
            mmd_data_mode: false,
            cl45: BTreeMap::new(),
            partner,
            partner_eee,
            reset_until: None,
            aneg_at: None,
            aneg_done: partner,
            istat: 0,
            shadow: [0; 32],
            shadow_sel: 0,
            fet_shadow: BTreeMap::new(),
        };
        p.defaults();
        p
    }

    fn defaults(&mut self) {
        self.regs.insert(MII_BMCR, BMCR_DEFAULT);
        match self.kind {
            PhyKind::MiiSerdes => {
                self.regs.insert(
                    MII_ADVERTISE,
                    ADVERTISE_1000XFULL | ADVERTISE_1000XHALF | ADVERTISE_1000XPAUSE,
                );
            }
            PhyKind::Fet => {
                self.regs.insert(
                    MII_ADVERTISE,
                    ADVERTISE_CSMA | ADVERTISE_ALL | ADVERTISE_PAUSE_CAP,
                );
            }
            PhyKind::Copper | PhyKind::Tbi => {
                self.regs.insert(
                    MII_ADVERTISE,
                    ADVERTISE_CSMA | ADVERTISE_ALL | ADVERTISE_PAUSE_CAP,
                );
                self.regs
                    .insert(MII_CTRL1000, ADVERTISE_1000FULL | ADVERTISE_1000HALF);
            }
        }
    }

    fn bmcr(&self) -> u16 {
        self.regs.get(&MII_BMCR).copied().unwrap_or(0)
    }

    fn link(&self) -> bool {
        let bmcr = self.bmcr();
        self.partner
            && self.reset_until.is_none()
            && bmcr & BMCR_PDOWN == 0
            && bmcr & BMCR_LOOPBACK == 0
            && (bmcr & BMCR_ANENABLE == 0 || self.aneg_done)
    }

    /// The resolved speed: `(1000?, 100?, full?)`.
    fn resolved(&self) -> (bool, bool, bool) {
        let bmcr = self.bmcr();
        if self.kind == PhyKind::MiiSerdes {
            return (
                true,
                false,
                bmcr & BMCR_ANENABLE != 0 || bmcr & BMCR_FULLDPLX != 0,
            );
        }
        if bmcr & BMCR_ANENABLE == 0 {
            return (
                bmcr & BMCR_SPEED1000 != 0,
                bmcr & BMCR_SPEED100 != 0,
                bmcr & BMCR_FULLDPLX != 0,
            );
        }
        let adv = self.regs.get(&MII_ADVERTISE).copied().unwrap_or(0);
        let c1000 = self.regs.get(&MII_CTRL1000).copied().unwrap_or(0);
        if c1000 & ADVERTISE_1000FULL != 0 {
            (true, false, true)
        } else if c1000 & ADVERTISE_1000HALF != 0 {
            (true, false, false)
        } else if adv & ADVERTISE_100FULL != 0 {
            (false, true, true)
        } else if adv & ADVERTISE_100HALF != 0 {
            (false, true, false)
        } else if adv & ADVERTISE_10FULL != 0 {
            (false, false, true)
        } else {
            (false, false, false)
        }
    }

    fn advance(&mut self, now: Instant) {
        if self.reset_until.is_some_and(|t| now >= t) {
            self.reset_until = None;
            self.regs.clear();
            self.defaults();
            self.aux_shadow = [0; 8];
            self.aneg_done = false;
            self.aneg_at = Some(now);
        }
        if let Some(t) = self.aneg_at
            && now >= t
        {
            self.aneg_at = None;
            self.aneg_done = true;
            self.istat |= 0x0002;
        }
    }

    fn read(&mut self, reg: u8) -> u16 {
        if let Some(v) = self.fet_shadow_reg(reg) {
            return self.fet_shadow.get(&v).copied().unwrap_or(0);
        }
        match reg {
            MII_BMCR => {
                let mut v = self.bmcr();
                if self.reset_until.is_some() {
                    v |= BMCR_RESET;
                }
                v
            }
            MII_BMSR => {
                // A FET has no extended status (no gigabit).
                let mut v = if self.kind == PhyKind::Fet {
                    0x7849
                } else {
                    0x7949
                };
                if self.link() {
                    v |= BMSR_LSTATUS;
                }
                if self.aneg_done {
                    v |= BMSR_ANEGCOMPLETE;
                }
                v
            }
            MII_PHYSID1 => physid(self.id).0,
            MII_PHYSID2 => physid(self.id).1,
            MII_LPA if self.kind == PhyKind::MiiSerdes => {
                if self.link() {
                    LPA_1000XFULL | LPA_1000XPAUSE | LPA_LPACK
                } else {
                    0
                }
            }
            MII_LPA => {
                if self.link() {
                    LPA_LPACK | LPA_PAUSE_CAP | ADVERTISE_ALL | ADVERTISE_CSMA
                } else {
                    0
                }
            }
            MII_STAT1000 => {
                if self.link() {
                    LPA_1000FULL | LPA_1000HALF
                } else {
                    0
                }
            }
            MII_TG3_AUX_CTRL => self.aux_shadow[self.aux_read_sel],
            MII_TG3_AUX_STAT => {
                if !self.link() {
                    return 0;
                }
                match self.resolved() {
                    (true, _, true) => 0x0700,
                    (true, _, false) => 0x0600,
                    (false, true, true) => 0x0500,
                    (false, true, false) => 0x0300,
                    (false, false, true) => 0x0200,
                    (false, false, false) => 0x0100,
                }
            }
            MII_TG3_ISTAT => core::mem::take(&mut self.istat),
            eth::mii::MII_ESTATUS if self.kind != PhyKind::Fet => {
                eth::mii::ESTATUS_1000_TFULL | eth::mii::ESTATUS_1000_THALF
            }
            0x1c if self.kind != PhyKind::Fet => {
                ((self.shadow_sel as u16) << 10) | self.shadow[self.shadow_sel]
            }
            MII_TG3_DSP_RW_PORT if self.dsp_ctrl == 0x0802 && self.dsp_addr & 0x1fff == 0x0200 => {
                let chan = usize::from(self.dsp_addr >> 13) & 3;
                let v = self.pattern[chan].get(self.pat_rd).copied().unwrap_or(0);
                self.pat_rd += 1;
                v
            }
            // The expansion interrupt status: a partner sending configuration words.
            MII_TG3_DSP_RW_PORT if self.dsp_addr == 0x0f01 => {
                if self.partner {
                    0x0020
                } else {
                    0
                }
            }
            MII_TG3_DSP_RW_PORT => self.dsp.get(&self.dsp_addr).copied().unwrap_or(0),
            MII_TG3_DSP_CONTROL => self.dsp_ctrl & !0x1000,
            MII_TG3_MMD_ADDRESS => {
                if self.mmd_data_mode {
                    self.cl45_read(self.mmd_devad, self.mmd_addr)
                } else {
                    self.mmd_addr
                }
            }
            r => self.regs.get(&r).copied().unwrap_or(0),
        }
    }

    fn cl45_read(&self, devad: u16, addr: u16) -> u16 {
        if devad == 7 && addr == tg3::phy::TG3_CL45_D7_EEERES_STAT {
            let adv = self
                .cl45
                .get(&(7, eth::mmd::MDIO_AN_EEE_ADV))
                .copied()
                .unwrap_or(0);
            if self.link() && self.partner_eee && adv & eth::mmd::MDIO_EEE_1000T != 0 {
                return tg3::phy::EEERES_LP_1000T;
            }
            return 0;
        }
        self.cl45.get(&(devad, addr)).copied().unwrap_or(0)
    }

    fn write(&mut self, now: Instant, cfg: &ModelConfig, reg: u8, v: u16) {
        if let Some(r) = self.fet_shadow_reg(reg) {
            self.fet_shadow.insert(r, v);
            return;
        }
        if reg == 0x1c {
            self.shadow_sel = usize::from((v >> 10) & 0x1f);
            if v & 0x8000 != 0 {
                self.shadow[self.shadow_sel] = v & 0x3ff;
            }
        }
        match reg {
            MII_BMCR => {
                if v & BMCR_RESET != 0 {
                    self.reset_until = Some(now + cfg.phy_reset_latency);
                    return;
                }
                let was_loop = self.bmcr() & BMCR_LOOPBACK != 0;
                self.regs.insert(MII_BMCR, v & !BMCR_ANRESTART);
                if v & BMCR_ANRESTART != 0
                    || (was_loop && v & BMCR_LOOPBACK == 0 && v & BMCR_ANENABLE != 0)
                {
                    self.aneg_done = false;
                    self.aneg_at = Some(now + cfg.autoneg_latency);
                }
            }
            MII_TG3_AUX_CTRL => {
                let sel = usize::from(v & 0x7);
                if sel == 7 && v & MII_TG3_AUXCTL_MISC_WREN == 0 {
                    // A read select: (shadow << 12) | MISC.
                    self.aux_read_sel = usize::from((v >> 12) & 0x7);
                } else {
                    self.aux_shadow[sel] = v;
                }
            }
            MII_TG3_DSP_ADDRESS => self.dsp_addr = v,
            MII_TG3_DSP_CONTROL => {
                // The DSP macro: 0x0002 loads a channel's pattern, 0x0802
                // reads it back (`tg3_phy_write_and_check_testpat()`).
                let chan = usize::from(self.dsp_addr >> 13) & 3;
                if v == 0x0002 && self.dsp_addr & 0x1fff == 0x0200 {
                    self.pattern[chan].clear();
                }
                if v == 0x0802 {
                    self.pat_rd = 0;
                }
                self.dsp_ctrl = v;
            }
            MII_TG3_DSP_RW_PORT if self.dsp_ctrl == 0x0002 && self.dsp_addr & 0x1fff == 0x0200 => {
                let chan = usize::from(self.dsp_addr >> 13) & 3;
                self.pattern[chan].push(v);
            }
            MII_TG3_DSP_RW_PORT => {
                self.dsp.insert(self.dsp_addr, v);
            }
            MII_TG3_MMD_CTRL => {
                self.mmd_devad = v & 0x1f;
                self.mmd_data_mode = v & MII_TG3_MMD_CTRL_DATA_NOINC != 0;
            }
            MII_TG3_MMD_ADDRESS => {
                if self.mmd_data_mode {
                    self.cl45.insert((self.mmd_devad, self.mmd_addr), v);
                } else {
                    self.mmd_addr = v;
                }
            }
            r => {
                self.regs.insert(r, v);
            }
        }
    }

    /// A FET register that is in the shadow bank now.
    fn fet_shadow_reg(&self, reg: u8) -> Option<u8> {
        let sre = self.regs.get(&0x1f).copied().unwrap_or(0) & 0x0080 != 0;
        (self.kind == PhyKind::Fet && sre && (0x10..=0x1e).contains(&reg)).then_some(reg)
    }

    fn next_wake(&self) -> Option<Instant> {
        match (self.reset_until, self.aneg_at) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
}

/// The far end of a TBI link: a clause-37 autonegotiating partner.
#[derive(Debug, Clone, Copy, Default)]
struct TbiPartner {
    /// Looks at our configuration words (ours non-zero, `SEND_CONFIGS` on).
    seen: u32,
    /// We went idle after it acknowledged: it goes idle too.
    idle: bool,
}

/// The partner's 1000BASE-X configuration word: full duplex, symmetric PAUSE.
const PARTNER_WORD: u32 = 0x2000 | 0x8000;
/// `ANEG_CFG_ACK`.
const CFG_ACK: u32 = 0x40;

/// The software Tigon3.
pub struct Tg3Model {
    cfg: ModelConfig,
    presence: Presence,
    /// Configuration space (and BAR0's first 256 bytes).
    config: [u8; 256],
    regs: BTreeMap<usize, u32>,
    sram: BTreeMap<u32, u32>,
    nvram: Vec<u8>,
    ape: BTreeMap<usize, u32>,
    ape_event_pending_at: Option<Instant>,
    phy: PhyModel,
    mi_busy_until: Option<Instant>,
    mi_pending: Option<u32>,
    fw_ready_at: Option<Instant>,
    faults: Vec<Fault>,
    // Data path.
    tx_cons: u32,
    std_cons: u32,
    jmb_cons: u32,
    ret_prod: u32,
    tag: u8,
    status_bits: u32,
    irq_line: bool,
    last_link: bool,
    transmitted: Vec<TxFrame>,
    stats: BTreeMap<usize, u32>,
    /// `struct tg3_hw_stats` totals by offset (parts before the 5705).
    stats64: BTreeMap<usize, u64>,
    rx_dropped: u32,
    // The TBI SerDes.
    mac_status_latch: u32,
    last_pcs: bool,
    last_rcvd_cfg: bool,
    tbi: TbiPartner,
    sg_aneg_at: Option<Instant>,
    sg_done: bool,
    // What the model saw the driver get wrong.
    last_bar_write: bool,
    back_to_back: u32,
    lost: Vec<usize>,
    misplaced_mbox: u32,
    /// The 5906's VCPU was told of the reset (`VCPU_STATUS_DRV_RESET`, the
    /// CPU not halted) and will report `VCPU_STATUS_INIT_DONE`.
    vcpu_ok: bool,
    /// The CPUs' scratch memory, by indirect register address
    /// (`RX_CPU_SCRATCH_BASE`, `TX_CPU_SCRATCH_BASE`).
    scratch: BTreeMap<u32, u32>,
    /// The 5701 A0 fix runs on the RX CPU.
    fix_running: bool,
    /// The TSO firmware runs (TX CPU, or the 5705's RX CPU).
    tso_running: bool,
    /// TSO frames dropped for want of running TSO firmware.
    tso_dropped: u32,
}

/// `MAC_TX_STATS_*`/`MAC_RX_STATS_*` the model counts.
mod stat {
    pub(crate) const TX_OCTETS: usize = 0x800;
    pub(crate) const TX_UCAST: usize = 0x86c;
    pub(crate) const TX_MCAST: usize = 0x870;
    pub(crate) const TX_BCAST: usize = 0x874;
    pub(crate) const RX_OCTETS: usize = 0x880;
    pub(crate) const RX_UCAST: usize = 0x88c;
    pub(crate) const RX_MCAST: usize = 0x890;
    pub(crate) const RX_BCAST: usize = 0x894;
    pub(crate) const RX_FCS_ERRORS: usize = 0x898;
}

/// Where the statistics block holds the same counters (`struct
/// tg3_hw_stats`: the receive MAC's at 0x100, the transmit MAC's at
/// 0x308, each 64-bit where the registers are 32-bit).
const fn block_offset(reg: usize) -> usize {
    if reg >= 0x880 {
        0x100 + (reg - 0x880) * 2
    } else {
        0x308 + (reg - 0x800) * 2
    }
}

fn mode_enabled(m: &BTreeMap<usize, u32>, reg: hw::Reg<u32>) -> bool {
    m.get(&reg.offset).copied().unwrap_or(0) & regs::mode::ENABLE != 0
}

/// `GRCMBOX_BASE`.
const GRCMBOX_BASE: usize = 0x5600;

impl Tg3Model {
    /// A model with `cfg`, powered on with the bootcode done.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let chip = cfg.chip;
        let mut config = [0u8; 256];
        let put16 =
            |c: &mut [u8; 256], o: usize, v: u16| c[o..o + 2].copy_from_slice(&v.to_le_bytes());
        let put32 =
            |c: &mut [u8; 256], o: usize, v: u32| c[o..o + 4].copy_from_slice(&v.to_le_bytes());
        put16(&mut config, 0x00, 0x14e4);
        put16(&mut config, 0x02, chip.device_id());
        put16(&mut config, 0x04, 0x0006);
        put16(&mut config, 0x06, 0x0010);
        put32(&mut config, 0x08, 0x0200_0000);
        put16(&mut config, 0x2c, 0x14e4);
        put16(&mut config, 0x2e, 0x1f5b);
        config[0x0c] = 0x10;
        config[0x0d] = 0x40;
        let cap = chip.pcie_cap();
        config[0x34] = 0x48;
        // A power-management capability pointing at PCI Express or PCI-X.
        config[0x48] = 0x01;
        config[0x49] = cap as u8;
        put16(&mut config, 0x4a, 0x0003);
        if chip.pcie() {
            config[cap] = 0x10;
            config[cap + 1] = 0;
            put16(&mut config, cap + 2, 0x0002);
            put32(&mut config, cap + 4, 0x0000_8d81);
            put16(&mut config, cap + 8, 0x2810);
            put32(&mut config, cap + 0xc, 0x0007_2c11);
            put16(&mut config, cap + 0x10, 0x0000);
        } else {
            // PCI-X: PCI_X_CMD with relaxed ordering and 1 KiB reads,
            // PCI_X_STATUS with function 0.
            config[cap] = regs::pcix::CAP_ID;
            config[cap + 1] = 0;
            put16(&mut config, cap + 2, regs::pcix::CMD_ERO | 0x0004);
            put32(&mut config, cap + 4, 0x0001_0000);
        }
        put32(&mut config, 0x68, chip.misc_rev() << 16);
        put32(&mut config, 0x70, regs::pcistate::INT_NOT_ACTIVE);
        if let Some((off, v)) = chip.prodid() {
            put32(&mut config, off, v);
        }
        // The NVRAM image: the bootcode magic, the size word (256 KiB, the
        // 16 bits at 0xf2 little-endian), the address at 0x7c (bytes 2..4
        // of the word) and 0x80.
        let mut nvram = vec![0u8; 256 * 1024];
        nvram[0..4].copy_from_slice(&tg3::wire::nvram::TG3_EEPROM_MAGIC.to_be_bytes());
        nvram[0xf2..0xf4].copy_from_slice(&256u16.to_le_bytes());
        nvram[0x7e..0x80].copy_from_slice(&cfg.mac[0..2]);
        nvram[0x80..0x84].copy_from_slice(&cfg.mac[2..6]);
        let (id, kind) = Self::phy_of(&cfg);
        let mut m = Self {
            presence: Presence::new(APE_BASE + APE_SIZE),
            config,
            regs: BTreeMap::new(),
            sram: BTreeMap::new(),
            nvram,
            ape: BTreeMap::new(),
            ape_event_pending_at: None,
            phy: PhyModel::new(id, kind, cfg.link_up, cfg.partner_eee),
            mi_busy_until: None,
            mi_pending: None,
            fw_ready_at: None,
            faults: Vec::new(),
            tx_cons: 0,
            std_cons: 0,
            jmb_cons: 0,
            ret_prod: 0,
            tag: 0,
            status_bits: 0,
            irq_line: false,
            last_link: cfg.link_up,
            transmitted: Vec::new(),
            stats: BTreeMap::new(),
            stats64: BTreeMap::new(),
            rx_dropped: 0,
            mac_status_latch: 0,
            last_pcs: false,
            last_rcvd_cfg: false,
            tbi: TbiPartner::default(),
            sg_aneg_at: None,
            sg_done: false,
            last_bar_write: false,
            back_to_back: 0,
            lost: Vec::new(),
            misplaced_mbox: 0,
            vcpu_ok: true,
            scratch: BTreeMap::new(),
            fix_running: false,
            tso_running: false,
            tso_dropped: 0,
            cfg,
        };
        m.power_on();
        m
    }

    /// The PHY id (`tg3`'s composition) and kind of a configuration.
    fn phy_of(cfg: &ModelConfig) -> (u32, PhyKind) {
        if cfg.chip.ext_phy() {
            let c22 = cfg.ext_phy.unwrap_or(if cfg.chip == Chip::Bcm57780 {
                tg3::wire::phylib::id::BCM57780 | 1
            } else {
                tg3::wire::phylib::id::BCM50610M | 1
            });
            let fet = matches!(
                c22 & tg3::wire::phylib::id::MODEL_MASK,
                tg3::wire::phylib::id::BCMAC131 | 0x0000_8200
            );
            let kind = if fet { PhyKind::Fet } else { PhyKind::Copper };
            return (tg3::phy::compose_id((c22 >> 16) as u16, c22 as u16), kind);
        }
        if cfg.chip == Chip::Bcm5720 && cfg.serdes {
            (phy_id::BCM5718S, PhyKind::MiiSerdes)
        } else {
            (cfg.chip.phy_id(), cfg.chip.phy_kind())
        }
    }

    /// The MDIO address the PHY answers at (a 5720 fiber port: 8).
    fn phy_addr(&self) -> u32 {
        if self.cfg.chip == Chip::Bcm5720 && self.cfg.serdes {
            8
        } else {
            1
        }
    }

    fn power_on(&mut self) {
        self.regs
            .insert(regs::NVRAM_CFG1.offset, self.cfg.chip.nvram_cfg1());
        self.regs
            .insert(regs::GRC_MODE.offset, regs::grc_mode::HOST_STACKUP);
        self.sram_bootcode();
        self.sram
            .insert(sram::FIRMWARE_MBOX, !sram::FIRMWARE_MBOX_MAGIC1);
        if self.cfg.chip.vcpu() {
            self.regs
                .insert(regs::VCPU_STATUS.offset, regs::vcpu::STATUS_INIT_DONE);
        }
        self.ape
            .insert(regs::TG3_APE_SEG_SIG.offset, regs::ape::SEG_SIG_MAGIC);
        self.ape
            .insert(regs::TG3_APE_FW_STATUS.offset, regs::ape::FW_STATUS_READY);
    }

    /// What the bootcode leaves in NIC SRAM.
    fn sram_bootcode(&mut self) {
        let c = &self.cfg;
        let (id, kind) = Self::phy_of(c);
        let fiber = matches!(kind, PhyKind::MiiSerdes | PhyKind::Tbi);
        let mut cfg = if fiber {
            sram::cfg::PHY_TYPE_FIBER
        } else {
            sram::cfg::PHY_TYPE_COPPER
        } | sram::cfg::WOL_ENABLE;
        if c.asf {
            cfg |= sram::cfg::ASF_ENABLE;
        }
        if c.ape {
            cfg |= sram::cfg::APE_ENABLE;
        }
        if !c.is_nic {
            cfg |= sram::cfg::EEPROM_WP;
        }
        let (id1, id2) = physid(id);
        let mac = c.mac;
        let s = &mut self.sram;
        s.insert(sram::DATA_SIG, sram::DATA_SIG_MAGIC);
        s.insert(sram::DATA_CFG, cfg);
        s.insert(sram::DATA_VER, 1 << sram::DATA_VER_SHIFT);
        s.insert(sram::DATA_CFG_2, sram::cfg::LED_MODE_PHY_1);
        s.insert(sram::DATA_PHY_ID, (u32::from(id1) << 16) | u32::from(id2));
        s.insert(sram::DATA_CFG_4, c.cfg4);
        s.insert(sram::CPMU_STATUS, sram::CPMUSTAT_SIG);
        if c.mac_in_sram {
            s.insert(
                sram::MAC_ADDR_HIGH_MBOX,
                (0x484b << 16) | (u32::from(mac[0]) << 8) | u32::from(mac[1]),
            );
            s.insert(
                sram::MAC_ADDR_LOW_MBOX,
                u32::from_be_bytes([mac[2], mac[3], mac[4], mac[5]]),
            );
        }
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inject a fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Clear every sticky fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }
    fn take(&mut self, f: Fault) -> bool {
        if let Some(i) = self.faults.iter().position(|&x| x == f) {
            if f.once() {
                self.faults.remove(i);
            }
            true
        } else {
            false
        }
    }
    /// Leave the bus: every read is all ones from now on.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Frames sent so far, oldest first (drained).
    pub fn take_transmitted(&mut self) -> Vec<TxFrame> {
        core::mem::take(&mut self.transmitted)
    }
    /// Frames the receive path dropped (filter, no buffer, disabled, too long).
    #[must_use]
    pub fn rx_dropped(&self) -> u32 {
        self.rx_dropped
    }
    /// Register writes the 5701 lost because they followed another write
    /// with no read in between ("Back to back register writes can cause
    /// problems on these chips").
    #[must_use]
    pub fn lost_writes(&self) -> u32 {
        self.back_to_back
    }
    /// The offsets of those lost writes.
    #[must_use]
    pub fn lost_write_offsets(&self) -> &[usize] {
        &self.lost
    }
    /// Mailbox writes to where this chip has no mailbox (a 5906 written at
    /// the usual offsets rather than behind `GRCMBOX_BASE`).
    #[must_use]
    pub fn misplaced_mailbox_writes(&self) -> u32 {
        self.misplaced_mbox
    }
    /// The current status tag.
    #[must_use]
    pub fn tag(&self) -> u8 {
        self.tag
    }
    /// Connect or disconnect the link partner.
    pub fn set_link(&mut self, cx: &mut Ctx, up: bool) {
        self.phy.partner = up;
        if up {
            self.phy.aneg_done = false;
            self.phy.aneg_at = Some(cx.now() + self.cfg.autoneg_latency);
        }
        self.tbi = TbiPartner::default();
        self.sg_done = false;
        self.sg_aneg_at = None;
        if up && self.sg_hw_autoneg() {
            self.sg_aneg_at = Some(cx.now() + self.cfg.autoneg_latency);
        }
        self.serdes_status();
        self.check_link(cx);
    }
    /// A register as the driver last wrote it (for tests).
    #[must_use]
    pub fn reg(&self, off: usize) -> u32 {
        if off < 0x100 {
            return self.cfg32(off);
        }
        self.regs.get(&off).copied().unwrap_or(0)
    }
    /// A word of NIC SRAM.
    #[must_use]
    pub fn sram(&self, off: u32) -> u32 {
        self.sram.get(&off).copied().unwrap_or(0)
    }
    /// An APE register or shared-memory word.
    #[must_use]
    pub fn ape(&self, off: usize) -> u32 {
        self.ape.get(&off).copied().unwrap_or(0)
    }
    /// A PHY register (clause 22).
    #[must_use]
    pub fn phy_reg(&self, reg: u8) -> u16 {
        self.phy.regs.get(&reg).copied().unwrap_or(0)
    }
    /// A PHY DSP register.
    #[must_use]
    pub fn phy_dsp(&self, reg: u16) -> u16 {
        self.phy.dsp.get(&reg).copied().unwrap_or(0)
    }
    /// A Broadcom `0x1c` shadow register as last written.
    #[must_use]
    pub fn phy_shadow(&self, sel: usize) -> u16 {
        self.phy.shadow[sel & 0x1f]
    }
    /// A FET shadow-bank register.
    #[must_use]
    pub fn phy_fet_shadow(&self, reg: u8) -> u16 {
        self.phy.fet_shadow.get(&reg).copied().unwrap_or(0)
    }
    /// A word of CPU scratch memory (by indirect register address).
    #[must_use]
    pub fn scratch(&self, at: u32) -> u32 {
        self.scratch.get(&at).copied().unwrap_or(0)
    }
    /// The 5701 A0 fix firmware runs.
    #[must_use]
    pub fn fix_running(&self) -> bool {
        self.fix_running
    }
    /// The TSO firmware runs.
    #[must_use]
    pub fn tso_running(&self) -> bool {
        self.tso_running
    }
    /// TSO frames dropped because no TSO firmware ran.
    #[must_use]
    pub fn tso_dropped(&self) -> u32 {
        self.tso_dropped
    }

    // --------------------------------------------------------------
    // The on-chip CPUs
    // --------------------------------------------------------------

    /// A part whose TSO is firmware's (5703, 5704, 5705).
    fn fw_tso_chip(&self) -> bool {
        matches!(
            self.cfg.chip,
            Chip::Bcm5703S | Chip::Bcm5704 | Chip::Bcm5704S | Chip::Bcm5705
        )
    }

    /// Does the image sit at `scratch(base + (base_addr & 0xffff) + 4 i)`
    /// (configuration-space scratch, or on the 5705 NIC SRAM)?
    fn image_at(&self, img: &[u8], base: u32, sram: bool) -> bool {
        let Some(h) = tg3::wire::fw::Header::decode(img) else {
            return false;
        };
        let data = &img[tg3::wire::fw::HDR_LEN..];
        data.as_chunks::<4>().0.iter().enumerate().all(|(i, w)| {
            let at = base + (h.base_addr & 0xffff) + 4 * i as u32;
            let want = u32::from_be_bytes([w[0], w[1], w[2], w[3]]);
            if sram {
                self.sram(at) == want
            } else {
                self.scratch(at) == want
            }
        })
    }

    /// The driver released a halted CPU at `mode_reg`: what runs is the
    /// expected image if every word is in its scratch and the PC is the
    /// image's start (and, on the 5705, the MBUF pool clear of it).
    fn cpu_started(&mut self, mode_reg: u32) {
        let Some(img) = self.cfg.firmware.clone() else {
            return;
        };
        let Some(h) = tg3::wire::fw::Header::decode(&img) else {
            return;
        };
        let pc = self.reg(mode_reg as usize + regs::cpu::PC as usize);
        if pc != h.base_addr {
            return;
        }
        let rx = mode_reg == regs::cpu::RX_CPU_BASE;
        match self.cfg.chip {
            Chip::Bcm5701A0 if rx => {
                self.fix_running = self.image_at(&img, regs::cpu::RX_SCRATCH_BASE, false)
                    && self.image_at(&img, regs::cpu::TX_SCRATCH_BASE, false);
            }
            Chip::Bcm5705 if rx => {
                let end = sram::MBUF_POOL_BASE5705 + h.len;
                self.tso_running = self.image_at(&img, sram::MBUF_POOL_BASE5705, true)
                    && self.reg(regs::BUFMGR_MB_POOL_ADDR.offset) >= end;
            }
            c if !rx && c.pre_5705() => {
                self.tso_running = self.image_at(&img, regs::cpu::TX_SCRATCH_BASE, false);
            }
            _ => {}
        }
    }

    // --------------------------------------------------------------
    // Configuration space
    // --------------------------------------------------------------

    fn cfg32(&self, off: usize) -> u32 {
        let o = off & !3;
        u32::from_le_bytes([
            self.config[o],
            self.config[o + 1],
            self.config[o + 2],
            self.config[o + 3],
        ])
    }

    /// A PCI-X 5700/5701 in PCI-X mode, whose BAR0 window onto NIC SRAM
    /// does not work (the driver must go through configuration space).
    fn sram_by_config_only(&self) -> bool {
        self.cfg.chip.is_5701() && self.cfg.pcix_mode
    }

    /// A configuration-space read of `width` at `off`.
    #[must_use]
    pub fn config_read(&self, off: u16, width: Width) -> u64 {
        if !self.presence.is_present() || usize::from(off) + width.bytes() > 256 {
            return width.mask();
        }
        if off & !3 == 0x84 {
            // TG3PCI_MEM_WIN_DATA: the NIC SRAM word at the window address.
            let w = self.sram(self.cfg32(0x7c));
            return u64::from(w >> (8 * (off & 3))) & width.mask();
        }
        let o = usize::from(off);
        let mut v = 0u64;
        for i in 0..width.bytes() {
            v |= u64::from(self.config[o + i]) << (8 * i);
        }
        if off & !3 == 0x70 {
            // PCISTATE: INT_NOT_ACTIVE reflects the line, CONV_PCI_MODE the bus.
            let mut st = self.cfg32(0x70)
                & !(regs::pcistate::INT_NOT_ACTIVE | regs::pcistate::CONV_PCI_MODE);
            if !self.irq_asserted() {
                st |= regs::pcistate::INT_NOT_ACTIVE;
            }
            if self.cfg.chip.pcie() || !self.cfg.pcix_mode {
                st |= regs::pcistate::CONV_PCI_MODE;
            }
            return u64::from(st >> (8 * (off & 3))) & width.mask();
        }
        v
    }

    /// A configuration-space write.
    pub fn config_write(&mut self, off: u16, width: Width, value: u64) {
        if !self.presence.is_present() || usize::from(off) + width.bytes() > 256 {
            return;
        }
        if off == 0x84 && width == Width::W32 {
            let at = self.cfg32(0x7c);
            self.sram.insert(at, value as u32);
            return;
        }
        let o = usize::from(off);
        // Read-only: ids, the class, the capability list, the product id,
        // the revision in MISC_HOST_CTRL.
        let ro = |b: usize| {
            b < 0x04
                || (0x08..0x0c).contains(&b)
                || b == 0x34
                || (0x2c..0x30).contains(&b)
                || (0xbc..0xc0).contains(&b)
                || (0xf4..0xf8).contains(&b)
                || (0x6a..0x6c).contains(&b)
        };
        for i in 0..width.bytes() {
            let b = o + i;
            if !ro(b) {
                self.config[b] = (value >> (8 * i)) as u8;
            }
        }
    }

    /// A configuration-space read through [`ConfigSpace`]: a configuration
    /// cycle separates BAR writes (the 5701 loses only back-to-back ones).
    pub fn config_read_in(&mut self, off: u16, width: Width) -> u64 {
        self.last_bar_write = false;
        self.config_read(off, width)
    }

    /// A configuration-space write with the device's time (what
    /// [`ConfigSpace`] does): `TG3PCI_REG_DATA` writes the register
    /// `TG3PCI_REG_BASE_ADDR` names (`tg3_write_indirect_reg32()`).
    pub fn config_write_in(&mut self, cx: &mut Ctx, off: u16, width: Width, value: u64) {
        self.last_bar_write = false;
        self.config_write(off, width, value);
        if off == regs::TG3PCI_REG_DATA.offset as u16
            && width == Width::W32
            && self.presence.is_present()
        {
            let at = self.cfg32(regs::TG3PCI_REG_BASE_ADDR.offset) as usize;
            if (0x100..BAR0_SIZE).contains(&at) {
                self.write_reg(cx, at, value as u32);
            } else if (regs::cpu::RX_SCRATCH_BASE
                ..regs::cpu::TX_SCRATCH_BASE + regs::cpu::TX_SCRATCH_SIZE)
                .contains(&(at as u32))
            {
                self.scratch.insert(at as u32, value as u32);
            }
        }
    }

    // --------------------------------------------------------------
    // Time
    // --------------------------------------------------------------

    fn advance(&mut self, cx: &mut Ctx) {
        let now = cx.now();
        self.phy.advance(now);
        if self.mi_busy_until.is_some_and(|t| now >= t) {
            self.mi_busy_until = None;
        }
        if self.fw_ready_at.is_some_and(|t| now >= t) {
            self.fw_ready_at = None;
            if !self.has(Fault::NoBootcode) {
                self.sram
                    .insert(sram::FIRMWARE_MBOX, !sram::FIRMWARE_MBOX_MAGIC1);
                if self.cfg.chip.vcpu() && self.vcpu_ok {
                    let v = self.reg(regs::VCPU_STATUS.offset) | regs::vcpu::STATUS_INIT_DONE;
                    self.regs.insert(regs::VCPU_STATUS.offset, v);
                }
            }
        }
        if self.sg_aneg_at.is_some_and(|t| now >= t) {
            self.sg_aneg_at = None;
            self.sg_done = self.phy.partner;
        }
        if self.ape_event_pending_at.is_some_and(|t| now >= t) {
            self.ape_event_pending_at = None;
            let off = regs::TG3_APE_EVENT_STATUS.offset;
            let v = self.ape(off) & !regs::ape::EVENT_STATUS_EVENT_PENDING;
            self.ape.insert(off, v);
        }
        // The RX CPU acknowledges driver events at once.
        let ev = self
            .regs
            .get(&regs::GRC_RX_CPU_EVENT.offset)
            .copied()
            .unwrap_or(0);
        if ev & regs::rx_cpu_event::DRIVER_EVENT != 0 {
            self.regs.insert(
                regs::GRC_RX_CPU_EVENT.offset,
                ev & !regs::rx_cpu_event::DRIVER_EVENT,
            );
        }
        self.serdes_status();
        self.check_link(cx);
    }

    fn next_wake(&self) -> Option<Instant> {
        [
            self.phy.next_wake(),
            self.mi_busy_until,
            self.fw_ready_at,
            self.ape_event_pending_at,
            self.sg_aneg_at,
        ]
        .into_iter()
        .flatten()
        .min()
    }

    /// The link the data path sees: the PHY's, or the TBI SerDes's.
    fn link_up(&self) -> bool {
        if self.cfg.chip.phy_kind() == PhyKind::Tbi {
            self.tbi_pcs() && self.tbi_negotiated()
        } else {
            self.phy.link()
        }
    }

    fn check_link(&mut self, cx: &mut Ctx) {
        let up = self.link_up();
        if up != self.last_link {
            self.last_link = up;
            let ev = self.regs.get(&regs::MAC_EVENT.offset).copied().unwrap_or(0);
            if ev & regs::mac_event::LNKSTATE_CHANGED != 0 {
                self.status_bits |= SD_STATUS_LINK_CHG;
                self.update_status(cx);
            }
        }
    }

    // --------------------------------------------------------------
    // The TBI SerDes (5703S, 5704S)
    // --------------------------------------------------------------

    fn mac_mode(&self) -> u32 {
        self.reg(regs::MAC_MODE.offset)
    }

    /// The PCS is in sync: a partner, and the MAC in TBI mode.
    fn tbi_pcs(&self) -> bool {
        self.cfg.chip.phy_kind() == PhyKind::Tbi
            && self.phy.partner
            && self.mac_mode() & regs::mac_mode::PORT_MODE_MASK == regs::mac_mode::PORT_MODE_TBI
    }

    /// The 5704S runs hardware autonegotiation (`SG_DIG_USING_HW_AUTONEG`
    /// without the soft reset).
    fn sg_hw_autoneg(&self) -> bool {
        let c = self.reg(regs::SG_DIG_CTRL.offset);
        self.cfg.chip == Chip::Bcm5704S
            && c & regs::sg_dig::USING_HW_AUTONEG != 0
            && c & regs::sg_dig::SOFT_RESET == 0
    }

    /// The partner finished negotiating (by hardware or by the driver's
    /// state machine).
    fn tbi_negotiated(&self) -> bool {
        if self.sg_hw_autoneg() {
            self.sg_done
        } else {
            self.tbi.idle
        }
    }

    /// The partner is sending configuration words, and which.
    fn tbi_rx_config(&self) -> Option<u32> {
        if !self.tbi_pcs() || self.tbi_negotiated() {
            return None;
        }
        if self.tbi.seen >= 2 {
            Some(PARTNER_WORD | CFG_ACK)
        } else {
            Some(PARTNER_WORD)
        }
    }

    /// Re-derive the live `MAC_STATUS` bits and latch their changes.
    fn serdes_status(&mut self) {
        if self.cfg.chip.phy_kind() != PhyKind::Tbi {
            return;
        }
        let pcs = self.tbi_pcs();
        let cfg = self.tbi_rx_config().is_some();
        if pcs != self.last_pcs {
            self.mac_status_latch |=
                regs::mac_status::SYNC_CHANGED | regs::mac_status::LNKSTATE_CHANGED;
            self.last_pcs = pcs;
        }
        if cfg != self.last_rcvd_cfg {
            self.mac_status_latch |= regs::mac_status::CFG_CHANGED;
            self.last_rcvd_cfg = cfg;
        }
    }

    fn mac_status(&mut self) -> u32 {
        self.serdes_status();
        let mut v = self.mac_status_latch;
        if self.tbi_pcs() {
            v |= regs::mac_status::PCS_SYNCED | regs::mac_status::SIGNAL_DET;
        }
        if self.tbi_rx_config().is_some() {
            v |= regs::mac_status::RCVD_CFG;
        }
        // The partner watches our configuration words.
        let sending = self.mac_mode() & regs::mac_mode::SEND_CONFIGS != 0
            && self.reg(regs::MAC_TX_AUTO_NEG.offset) != 0;
        if self.tbi_pcs() && !self.sg_hw_autoneg() {
            if sending {
                self.tbi.seen = self.tbi.seen.saturating_add(1);
            } else if self.tbi.seen >= 2 && self.mac_mode() & regs::mac_mode::SEND_CONFIGS == 0 {
                self.tbi.idle = true;
            }
        }
        v
    }

    // --------------------------------------------------------------
    // Registers
    // --------------------------------------------------------------

    fn reset_core(&mut self, cx: &mut Ctx) {
        // The 5906's VCPU boots only if told the driver is resetting it
        // and it is not halted.
        if self.cfg.chip.vcpu() {
            self.vcpu_ok = self.reg(regs::VCPU_STATUS.offset) & regs::vcpu::STATUS_DRV_RESET != 0
                && self.reg(regs::GRC_VCPU_EXT_CTRL.offset) & regs::vcpu::EXT_CTRL_HALT_CPU == 0;
        }
        // The core-clock reset returns every block to its reset state.
        let keep = [
            regs::NVRAM_CFG1.offset,
            regs::GRC_MODE.offset,
            regs::TG3_LSO_RD_DMA_CRPTEN_CTRL.offset,
        ];
        // The CPMU (0x3600..0x3700) is its own power domain: a core reset
        // leaves it (Linux sets up EEE before the reset).
        let saved: Vec<(usize, u32)> = self
            .regs
            .iter()
            .filter(|(k, _)| keep.contains(k) || (0x3600..0x3700).contains(*k))
            .map(|(k, v)| (*k, *v))
            .collect();
        self.regs.clear();
        for (k, v) in saved {
            self.regs.insert(k, v);
        }
        self.regs
            .insert(regs::NVRAM_CFG1.offset, self.cfg.chip.nvram_cfg1());
        // MISC_HOST_CTRL loses its low bits; PCISTATE its writable bits.
        let misc = self.cfg32(0x68) & 0xffff_0000;
        self.config[0x68..0x6c].copy_from_slice(&misc.to_le_bytes());
        self.config[0x70..0x74].copy_from_slice(&0u32.to_le_bytes());
        self.tx_cons = 0;
        self.std_cons = 0;
        self.jmb_cons = 0;
        self.ret_prod = 0;
        self.tag = 0;
        self.status_bits = 0;
        self.irq_line = false;
        self.mi_busy_until = None;
        self.mi_pending = None;
        self.mac_status_latch = 0;
        self.sg_aneg_at = None;
        self.sg_done = false;
        self.tbi = TbiPartner::default();
        // The CPUs restart the bootcode: loaded firmware is gone.
        self.fix_running = false;
        self.tso_running = false;
        // The bootcode restarts and re-publishes its configuration.
        self.sram_bootcode();
        self.fw_ready_at = Some(cx.now() + self.cfg.boot_latency);
        if self.has(Fault::NoBootcode) {
            self.fw_ready_at = None;
        }
    }

    /// The mailbox a BAR0 offset is on this chip, by its usual offset
    /// (the 5906's are behind `GRCMBOX_BASE`).
    fn mailbox(&self, off: usize) -> Option<usize> {
        if self.cfg.chip.vcpu() {
            (0x5800..0x5a00).contains(&off).then(|| off - GRCMBOX_BASE)
        } else {
            (0x200..0x400).contains(&off).then_some(off)
        }
    }

    fn read32(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        catch_up(self, cx);
        self.last_bar_write = false;
        if off < 0x100 {
            if self.sram_by_config_only() && (off == 0x7c || off == 0x84) {
                // The BAR0 mirror of the SRAM window does not work here.
                return 0xdead_beef;
            }
            return self.config_read(off as u16, Width::W32) as u32;
        }
        if off >= APE_BASE {
            return self.ape_read(off - APE_BASE);
        }
        if (regs::NIC_SRAM_WIN_BASE.offset..BAR0_SIZE).contains(&off) {
            let base = self.cfg32(0x7c) & !0x7fff;
            return self.sram(base + (off - 0x8000) as u32);
        }
        if let Some(m) = self.mailbox(off) {
            return self.regs.get(&m).copied().unwrap_or(0);
        }
        let v = self.regs.get(&off).copied().unwrap_or(0);
        match off {
            o if o == regs::MAC_MI_COM.offset => {
                if self.mi_busy_until.is_some() || self.has(Fault::MdioStuck) {
                    v | 0x2000_0000
                } else {
                    if let Some(f) = self.mi_pending.take() {
                        let r = self.mdio(cx, f);
                        self.regs.insert(off, r);
                        return r;
                    }
                    v
                }
            }
            o if o == regs::NVRAM_SWARB.offset => v,
            o if o == regs::NVRAM_CMD.offset => v,
            o if o == regs::BUFMGR_MODE.offset && self.has(Fault::BufmgrStuck) => {
                v & !regs::mode::ENABLE
            }
            o if o == regs::BUFMGR_MODE.offset
                && self.cfg.chip.pre_5705()
                && self.reg(regs::BUFMGR_MB_POOL_SIZE.offset) == 0 =>
            {
                // No MBUF pool placed: the buffer manager never comes up.
                v & !regs::mode::ENABLE
            }
            o if o == regs::RCVBDI_MODE.offset && self.has(Fault::StopBlockStuck) => {
                v | regs::mode::ENABLE
            }
            o if (0x800..0x8c0).contains(&o) || (0x2240..0x2260).contains(&o) => {
                // Statistics: clear on read.
                self.stats.remove(&off).unwrap_or(0)
            }
            o if o == regs::MAC_STATUS.offset => self.mac_status(),
            o if o == regs::MAC_RX_AUTO_NEG.offset => self.tbi_rx_config().unwrap_or(0),
            o if o == regs::MAC_TX_STATUS.offset => {
                if self.cfg.chip == Chip::Bcm5714S && self.phy.link() {
                    regs::sg_dig::TX_STATUS_LINK_UP
                } else {
                    0
                }
            }
            o if o == regs::SG_DIG_STATUS.offset => {
                if self.cfg.chip == Chip::Bcm5720 && self.cfg.serdes {
                    regs::sg_dig::IS_SERDES
                } else if self.sg_hw_autoneg() && self.sg_done {
                    regs::sg_dig::AUTONEG_COMPLETE | regs::sg_dig::PARTNER_PAUSE_CAPABLE
                } else {
                    0
                }
            }
            o if o == regs::TG3_CPMU_STATUS.offset => 0,
            o if o == regs::OTP_STATUS.offset => regs::otp::STATUS_CMD_DONE,
            o if o == regs::RDMAC_STATUS.offset || o == regs::WDMAC_STATUS.offset => v,
            _ => v,
        }
    }

    fn write32(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        catch_up(self, cx);
        if off < 0x100 {
            if self.sram_by_config_only() && (off == 0x7c || off == 0x84) {
                return;
            }
            self.config_write(off as u16, Width::W32, u64::from(v));
            if off == 0x68 {
                self.update_irq();
            }
            self.last_bar_write = false;
            return;
        }
        if off >= APE_BASE {
            self.ape_write(cx, off - APE_BASE, v);
            return;
        }
        if (regs::NIC_SRAM_WIN_BASE.offset..BAR0_SIZE).contains(&off) {
            let base = self.cfg32(0x7c) & !0x7fff;
            self.sram.insert(base + (off - 0x8000) as u32, v);
            return;
        }
        if let Some(m) = self.mailbox(off) {
            self.last_bar_write = false;
            self.write_mailbox(cx, m, v);
            return;
        }
        if (0x200..0x400).contains(&off) || (0x5800..0x5a00).contains(&off) {
            // A mailbox this chip does not have where it was written.
            self.misplaced_mbox += 1;
            return;
        }
        if self.cfg.chip.is_5701() {
            if self.last_bar_write {
                // "Back to back register writes can cause problems": lost.
                self.back_to_back += 1;
                self.lost.push(off);
                return;
            }
            self.last_bar_write = true;
        }
        self.write_reg(cx, off, v);
    }

    fn write_mailbox(&mut self, cx: &mut Ctx, m: usize, v: u32) {
        self.regs.insert(m, v);
        if m == regs::MAILBOX_INTERRUPT_0.offset {
            self.update_irq();
        } else if m == regs::MAILBOX_SNDHOST_PROD_IDX_0.offset {
            self.run_tx(cx);
        }
    }

    /// A non-mailbox register write.
    fn write_reg(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        match off {
            o if o == regs::MAC_MI_COM.offset => {
                self.regs.insert(off, v);
                if v & 0x2000_0000 != 0 {
                    self.mi_pending = Some(v);
                    self.mi_busy_until = Some(cx.now() + self.cfg.mdio_latency);
                }
            }
            o if o == regs::GRC_MISC_CFG.offset => {
                if v & regs::grc_misc_cfg::CORECLK_RESET != 0 {
                    self.reset_core(cx);
                } else {
                    self.regs.insert(off, v);
                }
            }
            o if o == regs::NVRAM_SWARB.offset => {
                let mut cur = self.regs.get(&off).copied().unwrap_or(0);
                if v & regs::nvram::SWARB_REQ_SET1 != 0 && !self.has(Fault::NvramLockStuck) {
                    cur |= regs::nvram::SWARB_GNT1;
                }
                if v & regs::nvram::SWARB_REQ_CLR1 != 0 {
                    cur &= !regs::nvram::SWARB_GNT1;
                }
                self.regs.insert(off, cur);
            }
            o if o == regs::NVRAM_CMD.offset => {
                let mut done = v & !0x10;
                if v & 0x10 != 0 {
                    let grant = self.reg(regs::NVRAM_SWARB.offset) & regs::nvram::SWARB_GNT1 != 0;
                    let phys = self.reg(regs::NVRAM_ADDR.offset) & regs::nvram::ADDR_MSK;
                    // The AT45DB0x1B's page and offset back to a byte address.
                    let addr = if self.cfg.chip.atmel_pages() {
                        ((phys >> 9) * 264 + (phys & 0x1ff)) as usize
                    } else {
                        phys as usize
                    };
                    if grant && addr + 4 <= self.nvram.len() {
                        let w = u32::from_be_bytes([
                            self.nvram[addr],
                            self.nvram[addr + 1],
                            self.nvram[addr + 2],
                            self.nvram[addr + 3],
                        ]);
                        self.regs.insert(regs::NVRAM_RDDATA.offset, w);
                    }
                    done |= 0x8;
                }
                self.regs.insert(off, done);
            }
            o if o == regs::GRC_EEPROM_ADDR.offset => {
                // The 5701's serial EEPROM: a read completes at once, the
                // data "opposite the native endian format".
                let mut cur = v & !regs::eeprom::ADDR_COMPLETE;
                if v & regs::eeprom::ADDR_START != 0 && v & regs::eeprom::ADDR_READ != 0 {
                    let addr = (v & regs::eeprom::ADDR_ADDR_MASK) as usize;
                    let w = if self.cfg.chip.is_5701() && addr + 4 <= self.nvram.len() {
                        u32::from_le_bytes([
                            self.nvram[addr],
                            self.nvram[addr + 1],
                            self.nvram[addr + 2],
                            self.nvram[addr + 3],
                        ])
                    } else {
                        0xffff_ffff
                    };
                    self.regs.insert(regs::GRC_EEPROM_DATA.offset, w);
                    cur = (cur & !regs::eeprom::ADDR_START) | regs::eeprom::ADDR_COMPLETE;
                }
                self.regs.insert(off, cur);
            }
            o if o == regs::HOSTCC_MODE.offset => {
                self.regs.insert(off, v & !regs::hostcc::NOW);
                if v & regs::hostcc::NOW != 0 && v & regs::hostcc::ENABLE != 0 {
                    self.update_status(cx);
                }
            }
            o if o == regs::RX_CPU_MODE.offset || o == regs::TX_CPU_MODE.offset => {
                let was_halted = self.reg(off) & regs::cpu::MODE_HALT != 0;
                self.regs.insert(off, v);
                if was_halted && v & regs::cpu::MODE_HALT == 0 {
                    self.cpu_started(off as u32);
                }
            }
            o if o == regs::RX_CPU_PC.offset || o == regs::TX_CPU_PC.offset => {
                // The PC takes a write only while the CPU is halted.
                let mode = self.reg(off - regs::cpu::PC as usize);
                if mode & regs::cpu::MODE_HALT != 0 {
                    self.regs.insert(off, v);
                }
            }
            o if o == regs::GRC_RX_CPU_EVENT.offset => {
                self.regs.insert(off, v);
            }
            o if o == regs::HOSTCC_FLOW_ATTN.offset => {
                let cur = self.regs.get(&off).copied().unwrap_or(0);
                self.regs.insert(off, cur & !v);
            }
            o if o == regs::MAC_STATUS.offset => {
                // The change bits are write-one-to-clear.
                self.mac_status_latch &= !v;
            }
            o if o == regs::SG_DIG_CTRL.offset => {
                let was = self.sg_hw_autoneg();
                self.regs.insert(off, v);
                if v & regs::sg_dig::SOFT_RESET != 0 || !self.sg_hw_autoneg() {
                    self.sg_done = false;
                    self.sg_aneg_at = None;
                } else if !was && self.phy.partner {
                    self.sg_aneg_at = Some(cx.now() + self.cfg.autoneg_latency);
                }
            }
            _ => {
                self.regs.insert(off, v);
            }
        }
    }

    fn mdio(&mut self, cx: &mut Ctx, frame: u32) -> u32 {
        let phy_addr = (frame >> 21) & 0x1f;
        let reg = ((frame >> 16) & 0x1f) as u8;
        let cmd = (frame >> 26) & 0x3;
        // The PHY answers at its address only.
        if phy_addr != self.phy_addr() {
            return (frame & !0x2000_ffff) | 0x1000_0000 | 0xffff;
        }
        match cmd {
            regs::MI_COM_CMD_READ => {
                let v = self.phy.read(reg);
                (frame & !0x2000_ffff) | u32::from(v)
            }
            regs::MI_COM_CMD_WRITE => {
                let cfg = self.cfg.clone();
                self.phy.write(cx.now(), &cfg, reg, frame as u16);
                frame & !0x2000_0000
            }
            _ => frame & !0x2000_0000,
        }
    }

    fn ape_lock_regs(&self) -> (usize, usize) {
        match self.cfg.chip {
            Chip::Bcm5761 => (0x2c, 0x4c),
            _ => (0x8400, 0x8420),
        }
    }

    fn ape_read(&mut self, off: usize) -> u32 {
        self.ape.get(&off).copied().unwrap_or(0)
    }

    fn ape_write(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        let (req, gnt) = self.ape_lock_regs();
        if (req..req + 32).contains(&off) {
            // An APE that holds the lock grants someone else's bit.
            let grant = if self.has(Fault::ApeLockHeld) {
                0x8000_0000
            } else {
                v
            };
            self.ape.insert(gnt + (off - req), grant);
            return;
        }
        if (gnt..gnt + 32).contains(&off) {
            // Writing the grant releases (or revokes).
            let cur = self.ape(off);
            self.ape.insert(off, cur & !v);
            return;
        }
        if off == regs::TG3_APE_EVENT.offset {
            if v & regs::ape::EVENT_1 != 0 {
                self.ape_event_pending_at = Some(cx.now() + Duration::from_micros(20));
            }
            return;
        }
        self.ape.insert(off, v);
    }

    // --------------------------------------------------------------
    // Interrupts and the status block
    // --------------------------------------------------------------

    fn tagged(&self) -> bool {
        self.cfg32(0x68) & regs::misc_host_ctrl::TAGGED_STATUS != 0
    }

    fn update_irq(&mut self) {
        let mbox = self
            .regs
            .get(&regs::MAILBOX_INTERRUPT_0.offset)
            .copied()
            .unwrap_or(1);
        let masked = self.cfg32(0x68) & regs::misc_host_ctrl::MASK_PCI_INT != 0;
        let pending = if self.tagged() {
            mbox != 1 && (mbox >> 24) as u8 != self.tag
        } else {
            mbox == 0 && self.status_bits & SD_STATUS_UPDATED != 0
        };
        self.irq_line = !masked && pending;
    }

    /// The host coalescing engine writes the status block (if enabled)
    /// with a new tag; before the 5705, the statistics block too.
    fn update_status(&mut self, cx: &mut Ctx) {
        if !mode_enabled(&self.regs, regs::HOSTCC_MODE) {
            return;
        }
        let hi = u64::from(self.reg(regs::HOSTCC_STATUS_BLK_HOST_ADDR_HIGH.offset));
        let lo = u64::from(self.reg(regs::HOSTCC_STATUS_BLK_HOST_ADDR_LOW.offset));
        let addr = (hi << 32) | lo;
        if addr == 0 {
            return;
        }
        if self.cfg.chip.pre_5705() {
            let hi = u64::from(self.reg(regs::HOSTCC_STATS_BLK_HOST_ADDR_HIGH.offset));
            let lo = u64::from(self.reg(regs::HOSTCC_STATS_BLK_HOST_ADDR_LOW.offset));
            let stats = (hi << 32) | lo;
            if stats == 0 || self.reg(regs::HOSTCC_STATS_BLK_NIC_ADDR.offset) != sram::STATS_BLK {
                // The coalescing engine has nowhere to put the statistics.
                return;
            }
            for (&off, &v) in &self.stats64 {
                let mut w = [0u8; 8];
                w[0..4].copy_from_slice(&((v >> 32) as u32).to_le_bytes());
                w[4..8].copy_from_slice(&(v as u32).to_le_bytes());
                cx.write(BusAddr(stats + off as u64), &w);
            }
        }
        if self.take(Fault::DmaError) {
            self.status_bits |= SD_STATUS_ERROR;
            self.regs.insert(regs::RDMAC_STATUS.offset, 0x8);
        }
        self.tag = self.tag.wrapping_add(1) & 0x7f;
        if self.tag == 0 {
            self.tag = 1;
        }
        self.status_bits |= SD_STATUS_UPDATED;
        let s = Status {
            status: self.status_bits,
            tag: self.tag,
            rx_std_consumer: self.std_cons as u16,
            rx_producer: self.ret_prod as u16,
            tx_consumer: self.tx_cons as u16,
        };
        // The host clears LINK_CHG in its copy; the chip reports it once.
        self.status_bits &= !SD_STATUS_LINK_CHG;
        cx.write(BusAddr(addr), &s.encode());
        self.update_irq();
    }

    // --------------------------------------------------------------
    // Transmit
    // --------------------------------------------------------------

    fn bdinfo(&self, at: u32) -> (u64, u32) {
        let hi = u64::from(self.sram(at + bdinfo::HOST_ADDR));
        let lo = u64::from(self.sram(at + bdinfo::HOST_ADDR + 4));
        ((hi << 32) | lo, self.sram(at + bdinfo::MAXLEN_FLAGS))
    }

    /// Parts before the 5705 run their DMA engines only with the blocks
    /// the 5705 lost enabled (`DMAC_MODE`, `MBFREE_MODE`, `RCVLSC_MODE`).
    fn old_blocks_enabled(&self) -> bool {
        !self.cfg.chip.pre_5705()
            || (mode_enabled(&self.regs, regs::DMAC_MODE)
                && mode_enabled(&self.regs, regs::MBFREE_MODE)
                && mode_enabled(&self.regs, regs::RCVLSC_MODE))
    }

    fn run_tx(&mut self, cx: &mut Ctx) {
        let enabled = mode_enabled(&self.regs, regs::SNDBDI_MODE)
            && self.reg(regs::MAC_TX_MODE.offset) & regs::tx_mode::ENABLE != 0
            && self.old_blocks_enabled();
        if !enabled {
            return;
        }
        let (ring, maxlen) = self.bdinfo(sram::SEND_RCB);
        let size = maxlen >> bdinfo::FLAGS_MAXLEN_SHIFT;
        if ring == 0 || size == 0 {
            return;
        }
        if self.cfg.chip.pre_5705()
            && self.sram(sram::SEND_RCB + bdinfo::NIC_ADDR) != sram::TX_BUFFER_DESC
        {
            return;
        }
        let prod = self.reg(regs::MAILBOX_SNDHOST_PROD_IDX_0.offset) % size;
        let mut frame: Option<TxFrame> = None;
        while self.tx_cons != prod {
            let mut b = [0u8; TXD_SIZE];
            cx.read(
                BusAddr(ring + u64::from(self.tx_cons) * TXD_SIZE as u64),
                &mut b,
            );
            let bd = TxBd::decode(&b);
            if self.cfg.chip == Chip::Bcm5701A0 && !self.fix_running {
                // Without its fix the 5701 A0 moves nothing.
                return;
            }
            let f = frame.get_or_insert_with(|| TxFrame {
                bytes: Vec::new(),
                flags: bd.flags,
                mss: bd.mss,
                vlan: bd.vlan,
                bds: 0,
            });
            let mut data = vec![0u8; usize::from(bd.len)];
            cx.read(BusAddr(bd.addr), &mut data);
            f.bytes.extend_from_slice(&data);
            f.bds += 1;
            self.tx_cons = (self.tx_cons + 1) % size;
            if u32::from(bd.flags) & txflag::END != 0 {
                let f = frame.take().unwrap_or_else(|| unreachable!());
                if u32::from(f.flags) & txflag::CPU_PRE_DMA != 0
                    && self.fw_tso_chip()
                    && !self.tso_running
                {
                    // A TSO frame with no TSO firmware to segment it.
                    self.tso_dropped += 1;
                    continue;
                }
                self.count_tx(&f.bytes);
                self.transmitted.push(f);
            }
        }
        self.update_status(cx);
    }

    fn bump(&mut self, reg: usize, by: u32) {
        let v = self.stats.entry(reg).or_insert(0);
        *v = v.wrapping_add(by);
        let t = self.stats64.entry(block_offset(reg)).or_insert(0);
        *t = t.wrapping_add(u64::from(by));
    }

    fn count_tx(&mut self, f: &[u8]) {
        self.bump(stat::TX_OCTETS, f.len() as u32);
        let reg = if f.len() >= 6 && f[0..6] == [0xff; 6] {
            stat::TX_BCAST
        } else if f.first().is_some_and(|b| b & 1 != 0) {
            stat::TX_MCAST
        } else {
            stat::TX_UCAST
        };
        self.bump(reg, 1);
    }

    // --------------------------------------------------------------
    // Receive
    // --------------------------------------------------------------

    fn accepts(&self, frame: &[u8]) -> bool {
        if frame.len() < 14 {
            return false;
        }
        let rx_mode = self.reg(regs::MAC_RX_MODE.offset);
        if rx_mode & regs::rx_mode::PROMISC != 0 {
            return true;
        }
        let dst: [u8; 6] = frame[0..6].try_into().unwrap_or([0; 6]);
        if dst == [0xff; 6] {
            return true;
        }
        if dst[0] & 1 != 0 {
            let crc = eth::crc::crc32_le(!0, &dst);
            let bit = crc & 0x7f;
            let w = self.reg(regs::MAC_HASH_REG.at((bit >> 5) as usize, 4).offset);
            return w & (1 << (bit & 0x1f)) != 0;
        }
        let hi = self.reg(regs::MAC_ADDR_HIGH.offset);
        let lo = self.reg(regs::MAC_ADDR_LOW.offset);
        tg3::wire::nvram::mac_from_regs(hi, lo) == dst
    }

    /// The producer ring a frame of `len` bytes (with FCS) lands on:
    /// `(BD address, ring size, consumer, cookie ring)`, or `None` when
    /// it has no buffer.
    fn rx_ring_for(&mut self, cx: &mut Ctx, len: usize) -> Option<(RetBd, bool)> {
        let std_hi = u64::from(self.reg(regs::RCVDBDI_STD_BD.offset));
        let std_lo = u64::from(self.reg(regs::RCVDBDI_STD_BD.offset + 4));
        let std_ring = (std_hi << 32) | std_lo;
        let std_size = self.cfg.chip.std_ring();
        let std_prod = self.reg(regs::TG3_RX_STD_PROD_IDX_REG.offset) % std_size;
        if self.cfg.chip.pre_5705()
            && self.reg(regs::RCVDBDI_STD_BD.offset + 0xc) != sram::RX_BUFFER_DESC
        {
            return None;
        }
        // The standard ring takes frames that fit its advertised buffer.
        let std_max = (self.reg(regs::RCVDBDI_STD_BD.offset + 8) >> 2) & 0x3fff;
        let jmb_flags = self.reg(regs::RCVDBDI_JUMBO_BD.offset + 8);
        let jumbo_on = self.cfg.chip.jumbo_ring() != 0
            && jmb_flags & bdinfo::FLAGS_DISABLED == 0
            && jmb_flags >> bdinfo::FLAGS_MAXLEN_SHIFT == self.cfg.chip.jumbo_ring();
        let to_jumbo = jumbo_on && len > 1536.min(std_max.max(1536) as usize);
        if to_jumbo {
            // The extended BD (USE_EXT_RECV) is what the chip fetches.
            if jmb_flags & bdinfo::FLAGS_USE_EXT_RECV == 0 {
                return None;
            }
            let hi = u64::from(self.reg(regs::RCVDBDI_JUMBO_BD.offset));
            let lo = u64::from(self.reg(regs::RCVDBDI_JUMBO_BD.offset + 4));
            let ring = (hi << 32) | lo;
            let size = self.cfg.chip.jumbo_ring();
            let prod = self.reg(regs::TG3_RX_JMB_PROD_IDX_REG.offset) % size;
            if ring == 0 || self.jmb_cons == prod {
                return None;
            }
            let mut b = [0u8; RXD_SIZE];
            cx.read(BusAddr(ring + u64::from(self.jmb_cons) * 64 + 32), &mut b);
            self.jmb_cons = (self.jmb_cons + 1) % size;
            return Some((RetBd::decode(&b), true));
        }
        if std_ring == 0 || self.std_cons == std_prod {
            return None;
        }
        let mut b = [0u8; RXD_SIZE];
        cx.read(
            BusAddr(std_ring + u64::from(self.std_cons) * RXD_SIZE as u64),
            &mut b,
        );
        self.std_cons = (self.std_cons + 1) % std_size;
        Some((RetBd::decode(&b), false))
    }

    /// A frame arrives from the wire (without FCS; the model appends it).
    /// Returns whether a return BD was written.
    pub fn inject_frame(&mut self, cx: &mut Ctx, frame: &[u8]) -> bool {
        let enabled = self.presence.is_present()
            && (self.cfg.chip != Chip::Bcm5701A0 || self.fix_running)
            && self.reg(regs::MAC_RX_MODE.offset) & regs::rx_mode::ENABLE != 0
            && mode_enabled(&self.regs, regs::RCVBDI_MODE)
            && self.old_blocks_enabled()
            && self.link_up();
        if !enabled || !self.accepts(frame) {
            self.rx_dropped += 1;
            return false;
        }
        let mut data = frame.to_vec();
        let mut type_flags = wrx::flag::END;
        let mut err_vlan = 0u32;
        if data.len() >= 18
            && data[12..14] == [0x81, 0x00]
            && self.reg(regs::MAC_RX_MODE.offset) & regs::rx_mode::KEEP_VLAN_TAG == 0
        {
            let tci = u16::from_be_bytes([data[14], data[15]]);
            data.drain(12..16);
            type_flags |= wrx::flag::VLAN;
            err_vlan |= u32::from(tci);
        }
        // The MAC drops what is longer than MAC_RX_MTU_SIZE allows.
        if frame.len() + 4 > self.reg(regs::MAC_RX_MTU_SIZE.offset) as usize {
            self.rx_dropped += 1;
            return false;
        }
        let (ret_ring, ret_maxlen) = self.bdinfo(sram::RCV_RET_RCB);
        let ret_size = ret_maxlen >> bdinfo::FLAGS_MAXLEN_SHIFT;
        if ret_ring == 0 || ret_size != self.cfg.chip.ret_ring() {
            self.rx_dropped += 1;
            return false;
        }
        let Some((posted, jumbo)) = self.rx_ring_for(cx, data.len() + 4) else {
            self.rx_dropped += 1;
            return false;
        };
        if jumbo {
            type_flags |= wrx::flag::JUMBO;
        }
        let mut csum = 0u32;
        if data.len() >= 34 && data[12..14] == [0x08, 0x00] && matches!(data[23], 6 | 17) {
            type_flags |= wrx::flag::TCPUDP_CSUM | wrx::flag::IP_CSUM;
            if data[23] == 6 {
                type_flags |= wrx::flag::IS_TCP;
            }
            let ihl = usize::from(data[14] & 0xf) * 4;
            let ok = data.len() >= 14 + ihl && eth::ip::checksum(&data[14..14 + ihl]) == 0;
            csum = if ok { 0xffff_ffff } else { 0 };
        }
        let fcs = eth::crc::fcs(&data);
        data.extend_from_slice(&fcs.to_le_bytes());
        if self.take(Fault::RxCrcError) {
            err_vlan |= wrx::err::BAD_CRC;
            type_flags |= wrx::flag::ERROR;
            self.bump(stat::RX_FCS_ERRORS, 1);
        }
        let buf = (posted.idx_len & 0xffff) as usize;
        if data.len() > buf {
            err_vlan |= wrx::err::HUGE_FRAME;
            type_flags |= wrx::flag::ERROR;
        } else {
            cx.write(BusAddr(posted.addr), &data);
        }
        let ret = RetBd {
            addr: posted.addr,
            idx_len: data.len() as u32,
            type_flags,
            ip_tcp_csum: csum,
            err_vlan,
            opaque: posted.opaque,
        };
        cx.write(
            BusAddr(ret_ring + u64::from(self.ret_prod) * RXD_SIZE as u64),
            &ret.encode(),
        );
        self.ret_prod = (self.ret_prod + 1) % ret_size;
        self.bump(stat::RX_OCTETS, data.len() as u32);
        let reg = if frame[0..6] == [0xff; 6] {
            stat::RX_BCAST
        } else if frame[0] & 1 != 0 {
            stat::RX_MCAST
        } else {
            stat::RX_UCAST
        };
        self.bump(reg, 1);
        self.update_status(cx);
        true
    }
}

fn catch_up(m: &mut Tg3Model, cx: &mut Ctx) {
    m.advance(cx);
    if let Some(t) = m.next_wake() {
        cx.wake_at(t);
    }
}

impl Device for Tg3Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        let w = self.read32(cx, offset & !3);
        let sh = 8 * (offset & 3);
        u64::from(w >> sh) & width.mask()
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        let v = if width == Width::W32 {
            value as u32
        } else {
            let sh = 8 * (offset & 3);
            let mask = (width.mask() as u32) << sh;
            let cur = self.regs.get(&(offset & !3)).copied().unwrap_or(0);
            (cur & !mask) | (((value as u32) << sh) & mask)
        };
        self.write32(cx, offset & !3, v);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx);
        self.next_wake()
    }

    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.irq_line
    }
}

/// Configuration space of the model, as a [`PciConfig`] over the
/// simulation (so it and BAR0's mirror are one store).
#[derive(Clone, Copy)]
pub struct ConfigSpace<'s>(pub &'s Sim<Tg3Model>);

impl PciConfig for ConfigSpace<'_> {
    fn read32(&self, offset: u16) -> u32 {
        self.0
            .with_device(|m, _| m.config_read_in(offset, Width::W32) as u32)
    }
    fn write32(&self, offset: u16, value: u32) {
        self.0
            .with_device(|m, cx| m.config_write_in(cx, offset, Width::W32, u64::from(value)));
    }
    fn read16(&self, offset: u16) -> u16 {
        self.0
            .with_device(|m, _| m.config_read_in(offset, Width::W16) as u16)
    }
    fn read8(&self, offset: u16) -> u8 {
        self.0
            .with_device(|m, _| m.config_read_in(offset, Width::W8) as u8)
    }
    fn write16(&self, offset: u16, value: u16) {
        self.0
            .with_device(|m, cx| m.config_write_in(cx, offset, Width::W16, u64::from(value)));
    }
    fn write8(&self, offset: u16, value: u8) {
        self.0
            .with_device(|m, cx| m.config_write_in(cx, offset, Width::W8, u64::from(value)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn physid_inverts_compose() {
        for c in [
            Chip::Bcm5720,
            Chip::Bcm5761,
            Chip::Bcm5751,
            Chip::Bcm5704,
            Chip::Bcm5906,
        ] {
            let (a, b) = physid(c.phy_id());
            assert_eq!(tg3::phy::compose_id(a, b), c.phy_id());
        }
    }

    #[test]
    fn config_mirror() {
        let m = Tg3Model::new(ModelConfig::default());
        assert_eq!(m.config_read(0, Width::W16), 0x14e4);
        assert_eq!(m.config_read(0xf4, Width::W32), 0x0572_0000);
        assert_eq!(m.config_read(0x68, Width::W32) >> 16, 0xf000);
    }

    #[test]
    fn block_offsets_follow_the_struct() {
        assert_eq!(block_offset(stat::RX_OCTETS), 0x100);
        assert_eq!(block_offset(stat::RX_UCAST), 0x118);
        assert_eq!(block_offset(stat::TX_OCTETS), 0x308);
        assert_eq!(block_offset(stat::TX_UCAST), 0x3e0);
    }
}

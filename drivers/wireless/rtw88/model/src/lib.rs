//! # halos-rtw88-model
//!
//! A software rtw88 PCIe function behind its register file, implementing
//! [`sim::Device`]:
//!
//! * power: `REG_CR` reads `0xea` while the MAC is off; the power-on
//!   sequence's `APFM_ONMAC` (`0x05` bit 0) and the power-off's
//!   `APFM_OFFMAC` (bit 1) self-clear after [`ModelConfig::power_latency`]
//!   and switch the MAC; the power-ready bit (`0x06` bit 1) reads set;
//! * the e-fuse: an `EFUSE_CTRL` read command completes after
//!   [`ModelConfig::efuse_latency`] with the byte of [`ModelConfig::efuse`];
//! * the reserved page: the beacon-queue doorbell (`BCN_WORK`) copies the
//!   descriptor's packet into the TX FIFO and sets `BCN_VALID`;
//! * the DDMA engine: copies from the TX FIFO to on-chip memory,
//!   accumulating its own checksum (the XOR of the memory's dwords, which
//!   a correct trailer brings to zero) into `CHKSUM_STS`;
//! * the 3081 CPU: enabled with both memories downloaded and checked it
//!   reports `FW_INIT_RDY`, and the hardware feature report if asked; the
//!   8051 CPU: page writes through the `0x1000` window, `FWDL_CHK_RPT`,
//!   `WINTINI_RDY`/`RAM_DL_SEL` once restarted with `MCUFWDL_RDY`;
//! * the MAC: the link-list self-init, the H2C queue pointers;
//! * a minimal firmware: H2C mailboxes (`HMETFR` busy for
//!   [`ModelConfig::h2c_latency`]), a `QUERY_BT_MP_INFO` answered by a
//!   `C2H_BT_MP_INFO`, H2C packets on the H2C queue, the RPWM/CPWM
//!   power-mode handshake, a crash ([`Rtw88Model::crash`]);
//! * the DMA engine: on a TX doorbell it walks the queue's descriptors from
//!   its index to the host's, reading the packet descriptor and the frame
//!   from bus memory; data frames are echoed back on the RX ring (as
//!   frames with PHY status), H2C packets recorded; the device index
//!   follows and the queue's `DOK` interrupt is raised. RX buffers get an
//!   RX descriptor and the tag in their buffer descriptor;
//! * the PCIe PHY's MDIO and DBI windows;
//! * interrupts: write-one-to-clear `HISR0`/`HISR1`/`HISR3`, masks,
//!   `irq_asserted`;
//! * surprise removal ([`Rtw88Model::vanish`]).
//!
//! The model decodes with `rtw88::wire`/`rtw88::regs` and the chip row;
//! its behaviour (what a device does with them) is written here, from the
//! device's side.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(
    clippy::std_instead_of_core,
    clippy::alloc_instead_of_core,
    clippy::cast_possible_truncation,
    clippy::too_many_lines,
    clippy::wildcard_imports,
    clippy::struct_excessive_bools,
    clippy::many_single_char_names,
    clippy::collapsible_match
)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use hw::pci::PciId;
use hw::{BusAddr, Instant};
use rtw88::chip::ChipInfo;
use rtw88::irq::bits::{IMR_C2HCMD, IMR_ROK};
use rtw88::queue::TxQueue;
use rtw88::regs::{self, bits::*, ocp};
use rtw88::wire::bd::{RX_BD_SIZE, RxBd, TX_BD_SIZE, TXBD_OWN, TxBd, next_rx_tag};
use rtw88::wire::h2c::{self, H2cPktHdr};
use rtw88::wire::rxdesc::{RX_DESC_SIZE, RxDesc};
use rtw88::wire::txdesc::TxDesc;
use sim::pci::ConfigBytes;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// The model's BAR size (BAR2).
pub const BAR_SIZE: usize = 0x1_0000;

/// A fault the device or its firmware expresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// `APFM_ONMAC` never self-clears.
    NoPower,
    /// The e-fuse never answers.
    EfuseStuck,
    /// The beacon queue never reports `BCN_VALID`.
    BcnStuck,
    /// The DDMA engine never drops `OWN`.
    DdmaStuck,
    /// Every DDMA'd memory fails its checksum.
    FwChecksum,
    /// The CPU never reports ready.
    FwHang,
    /// ... and the key reads `ILLEGAL_KEY_GROUP`.
    FwBadKey,
    /// The link-list table never finishes its self-init.
    LltStuck,
    /// The H2C queue's pointers disagree after init.
    H2cQueueMismatch,
    /// The H2C mailboxes are never taken.
    BoxStuck,
    /// H2C queries are never answered.
    NoC2h,
    /// The power-mode request is never acknowledged.
    CpwmSilent,
    /// The 8051 download report never comes.
    LegacyNoReport,
}

/// What the device is and how fast it reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The chip row.
    pub chip: &'static ChipInfo,
    /// PCI device id.
    pub device_id: u16,
    /// The cut in `REG_SYS_CFG1`.
    pub cut: u8,
    /// 2T2R (`BIT_RF_TYPE_ID`).
    pub rf_2t2r: bool,
    /// The physical e-fuse.
    pub efuse: Vec<u8>,
    /// The hardware feature report (13 bytes after id and sequence).
    pub hw_feature: [u8; 13],
    /// `PCI_EXP_LNKCTL` in configuration space.
    pub lnkctl: u16,
    /// Power switch latency.
    pub power_latency: Duration,
    /// E-fuse byte latency.
    pub efuse_latency: Duration,
    /// CPU enable to firmware ready.
    pub fw_latency: Duration,
    /// A mailbox's busy time; an H2C to its C2H answer; RPWM to CPWM.
    pub h2c_latency: Duration,
    /// Echo every transmitted data frame back on the RX ring.
    pub loopback: bool,
    /// The MAC is already on at attach, as after a warm reboot.
    pub mac_on_at_start: bool,
}

impl ModelConfig {
    /// An RTL8822BE (`10ec:b822`), cut C, 2T2R.
    #[must_use]
    pub fn rtl8822b() -> Self {
        Self {
            chip: &rtw88::chip::RTL8822B,
            device_id: 0xb822,
            cut: 2,
            rf_2t2r: true,
            efuse: efuse_image(
                &rtw88::chip::RTL8822B,
                [0x00, 0xe0, 0x4c, 0x88, 0x22, 0xbe],
                2,
            ),
            hw_feature: hw_feature(7, 2),
            lnkctl: 0x0102,
            power_latency: Duration::from_micros(200),
            efuse_latency: Duration::from_micros(2),
            fw_latency: Duration::from_micros(500),
            h2c_latency: Duration::from_micros(50),
            loopback: true,
            mac_on_at_start: false,
        }
    }

    /// An RTL8822CE (`10ec:c822`), cut D.
    #[must_use]
    pub fn rtl8822c() -> Self {
        Self {
            chip: &rtw88::chip::RTL8822C,
            device_id: 0xc822,
            cut: 3,
            efuse: efuse_image(
                &rtw88::chip::RTL8822C,
                [0x00, 0xe0, 0x4c, 0x88, 0x22, 0xce],
                5,
            ),
            ..Self::rtl8822b()
        }
    }

    /// An RTL8821CE (`10ec:c821`), 1T1R.
    #[must_use]
    pub fn rtl8821c() -> Self {
        Self {
            chip: &rtw88::chip::RTL8821C,
            device_id: 0xc821,
            cut: 1,
            rf_2t2r: false,
            efuse: efuse_image(
                &rtw88::chip::RTL8821C,
                [0x00, 0xe0, 0x4c, 0x88, 0x21, 0xce],
                1,
            ),
            hw_feature: hw_feature(7, 1),
            ..Self::rtl8822b()
        }
    }

    /// An RTL8723DE (`10ec:d723`): the 8051 CPU.
    #[must_use]
    pub fn rtl8723d() -> Self {
        Self {
            chip: &rtw88::chip::RTL8723D,
            device_id: 0xd723,
            cut: 1,
            rf_2t2r: false,
            efuse: efuse_image(
                &rtw88::chip::RTL8723D,
                [0x00, 0xe0, 0x4c, 0x87, 0x23, 0xde],
                0,
            ),
            hw_feature: hw_feature(6, 1),
            ..Self::rtl8822b()
        }
    }

    /// An RTL8814AE (`10ec:8813`): no LTE coex, no feature report.
    #[must_use]
    pub fn rtl8814a() -> Self {
        Self {
            chip: &rtw88::chip::RTL8814A,
            device_id: 0x8813,
            cut: 2,
            efuse: efuse_image(
                &rtw88::chip::RTL8814A,
                [0x00, 0xe0, 0x4c, 0x88, 0x14, 0xae],
                1,
            ),
            ..Self::rtl8822b()
        }
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::rtl8822b()
    }
}

/// A feature report: bandwidth capability code and spatial streams.
#[must_use]
pub fn hw_feature(bw: u8, nss: u8) -> [u8; 13] {
    let mut r = [0u8; 13];
    let w1 = 1u32 | u32::from(bw) << 16 | u32::from(nss) << 19 | 2 << 21 | 3 << 26;
    r[4..8].copy_from_slice(&w1.to_le_bytes());
    r
}

/// A physical e-fuse for `chip`: the logical bytes this model's tests care
/// about (channel plan, crystal, RF board option, RFE option, the MAC
/// address), written as e-fuse entries (two-byte headers past block 15).
#[must_use]
pub fn efuse_image(chip: &ChipInfo, mac: [u8; 6], rfe: u8) -> Vec<u8> {
    let mut log = vec![0xffu8; usize::from(chip.log_efuse_size)];
    log[0xb8] = 0x20;
    log[0xb9] = 0x3c;
    log[0xba] = 0x1e;
    log[0xc1] = 0x21;
    log[0xca] = rfe;
    let m = usize::from(chip.efuse.mac_addr);
    log[m..m + 6].copy_from_slice(&mac);
    let mut phy = Vec::new();
    for blk in 0..log.len() / 8 {
        let words = &log[blk * 8..blk * 8 + 8];
        if words.iter().all(|&b| b == 0xff) {
            continue;
        }
        let mut en = 0u8;
        for i in 0..4 {
            if words[2 * i] == 0xff && words[2 * i + 1] == 0xff {
                en |= 1 << i;
            }
        }
        if blk < 15 {
            phy.push((blk as u8) << 4 | en);
        } else {
            phy.push(((blk as u8 & 0x7) << 5) | 0x0f);
            phy.push(((blk as u8 >> 3) << 4) | en);
        }
        for i in 0..4 {
            if en & (1 << i) == 0 {
                phy.extend_from_slice(&words[2 * i..2 * i + 2]);
            }
        }
    }
    phy.resize(usize::from(chip.phy_efuse_size), 0xff);
    phy
}

/// Configuration space: `10ec:device`, class `0x028000`, a PCIe
/// capability whose Link Control is `cfg.lnkctl`.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let mut c = ConfigBytes::new()
        .with_id(PciId::new(hw::pci::vendor::REALTEK, cfg.device_id))
        .with_subsystem(PciId::new(0x10ec, cfg.device_id))
        .with_class(0x02_8000);
    let mut body = [0u8; 0x3a];
    body[0] = 0x02;
    body[0x0e..0x10].copy_from_slice(&cfg.lnkctl.to_le_bytes());
    c.add_capability(0x10, 0x3c, &body);
    c
}

/// A 3081 firmware image: `dmem`/`imem` (and `emem`) bodies, each with a
/// trailer that makes the XOR of its dwords zero (this model's checksum).
#[must_use]
pub fn firmware_3081(version: (u16, u8, u8), feature: u32, mems: &[&[u8]]) -> Vec<u8> {
    let with_trailer = |b: &[u8]| {
        let mut v = b.to_vec();
        v.resize(b.len().div_ceil(4) * 4, 0);
        let x = v.chunks(4).fold(0u32, |a, w| {
            a ^ u32::from_le_bytes([w[0], w[1], w[2], w[3]])
        });
        v.extend_from_slice(&x.to_le_bytes());
        v.extend_from_slice(&0u32.to_le_bytes());
        v
    };
    let parts: Vec<Vec<u8>> = mems.iter().map(|m| with_trailer(m)).collect();
    let mut h = [0u8; 64];
    h[0..2].copy_from_slice(&0x88c0u16.to_le_bytes());
    h[4..6].copy_from_slice(&version.0.to_le_bytes());
    h[6] = version.1;
    h[7] = version.2;
    h[0x0c..0x10].copy_from_slice(&feature.to_le_bytes());
    h[0x1c..0x1e].copy_from_slice(&15u16.to_le_bytes());
    h[0x20..0x24].copy_from_slice(&(0x8000_0000 | ocp::DMEM).to_le_bytes());
    h[0x24..0x28].copy_from_slice(&((parts[0].len() - 8) as u32).to_le_bytes());
    h[0x30..0x34].copy_from_slice(&((parts[1].len() - 8) as u32).to_le_bytes());
    h[0x3c..0x40].copy_from_slice(&(0x8000_0000 | ocp::IMEM).to_le_bytes());
    if let Some(e) = parts.get(2) {
        h[0x18] = 1 << 4;
        h[0x34..0x38].copy_from_slice(&((e.len() - 8) as u32).to_le_bytes());
        h[0x38..0x3c].copy_from_slice(&(0x8000_0000 | ocp::EMEM).to_le_bytes());
    }
    let mut v = h.to_vec();
    for p in &parts {
        v.extend_from_slice(p);
    }
    v
}

/// A small 3081 firmware: a 5000-byte DMEM (two parts) and a 3000-byte IMEM,
/// version 9.9.15, with the LCLK, PG and TX-wake features.
#[must_use]
pub fn test_firmware() -> Vec<u8> {
    let d: Vec<u8> = (0..5000u32).map(|i| (i * 7) as u8).collect();
    let i: Vec<u8> = (0..3000u32).map(|i| (i ^ 0x5a) as u8).collect();
    firmware_3081((9, 9, 15), 0b1_1101, &[&d, &i])
}

/// A small 8051 firmware: a 32-byte header and `code` bytes.
#[must_use]
pub fn test_firmware_legacy() -> Vec<u8> {
    let mut v = vec![0u8; 32];
    v[0..2].copy_from_slice(&0x23d1u16.to_le_bytes());
    v[4..6].copy_from_slice(&48u16.to_le_bytes());
    v[6] = 0;
    v[7] = 0;
    v.extend((0..9000u32).map(|i| (i * 13) as u8));
    v
}

/// The firmware for `chip`.
#[must_use]
pub fn firmware_for(chip: &ChipInfo) -> Vec<u8> {
    if chip.is_3081() {
        test_firmware()
    } else {
        test_firmware_legacy()
    }
}

/// Something that happens later.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Later {
    Power { on: bool },
    Efuse,
    FwReady,
    LegacyReady,
    BoxTaken(u8),
    Rx(RxDesc, Vec<u8>),
    Cpwm(u8),
}

/// A TX queue or the RX ring as the registers describe it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct DevRing {
    hw: u16,
    host: u16,
}

/// Counters a test can check.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Stats {
    /// Power-on sequences completed.
    pub power_ons: u32,
    /// Power-off sequences completed.
    pub power_offs: u32,
    /// E-fuse bytes read.
    pub efuse_reads: u32,
    /// Reserved pages landed.
    pub rsvd_pages: u32,
    /// DDMA copies and their bytes.
    pub ddma: (u32, u64),
    /// Bytes written through the 8051 window.
    pub legacy_bytes: u64,
    /// MDIO writes (page, address, value).
    pub mdio: Vec<(u8, u8, u16)>,
    /// DBI writes (address, value).
    pub dbi: Vec<(u16, u8)>,
    /// RX packets delivered; dropped for want of a buffer.
    pub rx: (u32, u32),
}

/// The device.
pub struct Rtw88Model {
    cfg: ModelConfig,
    bus: Presence,
    regs: BTreeMap<usize, u32>,
    dbi: BTreeMap<u16, u8>,
    lte: BTreeMap<u16, u32>,
    powered: bool,
    cpu_running: bool,
    fifo: Vec<u8>,
    mem: BTreeMap<u32, u8>,
    xor: u32,
    legacy: Vec<u8>,
    tx: [DevRing; 8],
    rx: DevRing,
    rx_tag: u16,
    later: VecDeque<(Instant, Later)>,
    backlog: VecDeque<(RxDesc, Vec<u8>)>,
    faults: Vec<Fault>,
    /// What the device saw.
    pub stats: Stats,
    /// Every H2C mailbox command.
    pub h2c_cmds: Vec<[u8; 8]>,
    /// Every H2C packet (header, payload).
    pub h2c_pkts: Vec<(H2cPktHdr, Vec<u8>)>,
    /// Every data frame: (queue, packet descriptor, frame bytes).
    pub transmitted: Vec<(TxQueue, TxDesc, Vec<u8>)>,
    /// Every power-mode request written to RPWM.
    pub rpwm: Vec<u8>,
}

const CR: usize = 0x100;
const SYS_PW: usize = 0x04;
const MCUFW: usize = 0x80;

impl Rtw88Model {
    /// A powered-off device (or on, with [`ModelConfig::mac_on_at_start`]).
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            bus: Presence::new(BAR_SIZE),
            regs: BTreeMap::new(),
            dbi: BTreeMap::new(),
            lte: BTreeMap::new(),
            powered: cfg.mac_on_at_start,
            cpu_running: false,
            fifo: vec![0; 0x2000],
            mem: BTreeMap::new(),
            xor: 0,
            legacy: Vec::new(),
            tx: [DevRing::default(); 8],
            rx: DevRing::default(),
            rx_tag: 0,
            later: VecDeque::new(),
            backlog: VecDeque::new(),
            faults: Vec::new(),
            stats: Stats::default(),
            h2c_cmds: Vec::new(),
            h2c_pkts: Vec::new(),
            transmitted: Vec::new(),
            rpwm: Vec::new(),
            cfg,
        };
        let mut v = u32::from(m.cfg.cut) << BIT_SHIFT_CHIP_VER;
        if m.cfg.rf_2t2r {
            v |= BIT_RF_TYPE_ID;
        }
        m.set(regs::SYS_CFG1.offset, v);
        m
    }

    /// The configuration.
    #[must_use]
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// Inject a fault (stays until [`clear_faults`](Self::clear_faults)).
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }

    /// Remove every fault.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }

    fn has(&self, f: Fault) -> bool {
        self.faults.contains(&f)
    }

    /// Surprise removal: every read returns all ones from now on.
    pub fn vanish(&mut self) {
        self.bus.vanish();
    }

    /// Is the MAC powered?
    #[must_use]
    pub fn powered(&self) -> bool {
        self.powered
    }

    /// Is the firmware running?
    #[must_use]
    pub fn firmware_running(&self) -> bool {
        self.cpu_running
    }

    /// Bytes the DDMA engine wrote at OCP address `at`.
    #[must_use]
    pub fn mem(&self, at: u32, len: usize) -> Vec<u8> {
        (0..len as u32)
            .map(|i| self.mem.get(&(at + i)).copied().unwrap_or(0))
            .collect()
    }

    /// The code written through the 8051 window.
    #[must_use]
    pub fn legacy_code(&self) -> &[u8] {
        &self.legacy
    }

    /// A DBI byte.
    #[must_use]
    pub fn dbi(&self, addr: u16) -> u8 {
        self.dbi.get(&addr).copied().unwrap_or(0)
    }

    /// A register value as the model holds it.
    #[must_use]
    pub fn reg(&self, offset: usize) -> u32 {
        self.get(offset)
    }

    /// The firmware crashes: `REG_MCU_TST_CFG = VAL_FW_TRIGGER`, `C2HCMD`.
    pub fn crash(&mut self) {
        let v = (self.get(regs::MCU_TST_CFG.offset) & !0xff) | u32::from(VAL_FW_TRIGGER);
        self.set(regs::MCU_TST_CFG.offset, v);
        self.raise(regs::HISR0.offset, IMR_C2HCMD);
    }

    /// Deliver a C2H event with `id`, `seq` and `payload` on the RX ring.
    pub fn send_c2h(&mut self, cx: &mut Ctx, id: u8, seq: u8, payload: &[u8]) {
        let mut p = vec![id, seq];
        p.extend_from_slice(payload);
        let d = RxDesc {
            pkt_len: p.len() as u16,
            c2h: true,
            ..RxDesc::default()
        };
        self.rx_packet(cx, d, p);
    }

    fn get(&self, offset: usize) -> u32 {
        self.regs.get(&(offset & !3)).copied().unwrap_or(0)
    }

    fn set(&mut self, offset: usize, v: u32) {
        self.regs.insert(offset & !3, v);
    }

    fn get8(&self, offset: usize) -> u8 {
        (self.get(offset) >> ((offset & 3) * 8)) as u8
    }

    fn set8(&mut self, offset: usize, b: u8) {
        let sh = (offset & 3) * 8;
        let v = (self.get(offset) & !(0xff << sh)) | (u32::from(b) << sh);
        self.set(offset, v);
    }

    fn raise(&mut self, isr: usize, bits: u32) {
        let v = self.get(isr) | bits;
        self.set(isr, v);
    }

    fn after(&mut self, now: Instant, d: Duration, what: Later) {
        let at = now + d;
        let i = self
            .later
            .iter()
            .position(|(t, _)| *t > at)
            .unwrap_or(self.later.len());
        self.later.insert(i, (at, what));
    }

    fn is_3081(&self) -> bool {
        self.cfg.chip.is_3081()
    }

    // ------------------------------------------------------------------
    // DMA: rings
    // ------------------------------------------------------------------

    fn tx_ring(&self, q: TxQueue) -> (u16, BusAddr) {
        let len = q
            .num()
            .map_or(1, |n| (self.get(n) >> ((n & 2) * 8)) as u16 & 0xfff);
        (len, BusAddr(u64::from(self.get(q.desa()))))
    }

    fn tx_doorbell(&mut self, cx: &mut Ctx, q: TxQueue, host: u16) {
        let qi = q as usize;
        self.tx[qi].host = host & 0xfff;
        let (len, base) = self.tx_ring(q);
        let dma_on = self.powered && self.get(CR) & BIT_HCI_TXDMA_EN != 0;
        if len == 0 || self.tx[qi].host >= len || !dma_on || (q == TxQueue::H2c && !self.is_3081())
        {
            return;
        }
        let mut done = false;
        while self.tx[qi].hw != self.tx[qi].host && self.tx[qi].hw < len {
            let mut b = [0u8; TX_BD_SIZE];
            cx.read(
                BusAddr(base.0 + u64::from(self.tx[qi].hw) * TX_BD_SIZE as u64),
                &mut b,
            );
            let bd = TxBd::decode(&b);
            let mut d = vec![0u8; usize::from(bd.desc_len)];
            cx.read(BusAddr(u64::from(bd.desc_addr)), &mut d);
            let mut f = vec![0u8; usize::from(bd.frame_len)];
            cx.read(BusAddr(u64::from(bd.frame_addr)), &mut f);
            let desc = TxDesc::decode(&d).unwrap_or_default();
            if q == TxQueue::H2c {
                self.h2c_packet(&f);
            } else {
                self.transmitted.push((q, desc, f.clone()));
                if self.cfg.loopback {
                    let rd = RxDesc {
                        pkt_len: f.len() as u16,
                        drv_info_sz: 4,
                        phy_status: true,
                        rate: 0x0b,
                        ..RxDesc::default()
                    };
                    let mut p = vec![0u8; 32];
                    p.extend_from_slice(&f);
                    self.rx_packet(cx, rd, p);
                }
            }
            self.tx[qi].hw = (self.tx[qi].hw + 1) % len;
            done = true;
        }
        let hw = u32::from(self.tx[qi].hw) << 16 | u32::from(self.tx[qi].host);
        if let Some(i) = q.idx() {
            self.set(i, hw);
        }
        if done && let Some(d) = q.dok() {
            let isr = if d.isr3 {
                regs::HISR3.offset
            } else {
                regs::HISR0.offset
            };
            self.raise(isr, d.mask);
        }
    }

    fn h2c_packet(&mut self, p: &[u8]) {
        if let Some(h) = h2c::decode_packet(p) {
            let end = usize::from(h.total_len).min(p.len());
            self.h2c_pkts
                .push((h, p[h2c::H2C_PKT_HDR_SIZE.min(end)..end].to_vec()));
        }
    }

    fn rx_packet(&mut self, cx: &mut Ctx, d: RxDesc, payload: Vec<u8>) {
        if !self.try_rx(cx, d, &payload) {
            self.backlog.push_back((d, payload));
        }
    }

    fn try_rx(&mut self, cx: &mut Ctx, d: RxDesc, payload: &[u8]) -> bool {
        let num = regs::RXBD_NUM_MPDUQ.offset;
        let len = (self.get(num) >> ((num & 2) * 8)) as u16 & 0xfff;
        if len == 0 || !self.powered {
            self.stats.rx.1 += 1;
            return true;
        }
        let next = (self.rx.hw + 1) % len;
        if next == self.rx.host {
            return false;
        }
        let base = u64::from(self.get(regs::RXBD_DESA_MPDUQ.offset));
        let at = BusAddr(base + u64::from(self.rx.hw) * RX_BD_SIZE as u64);
        let mut b = [0u8; RX_BD_SIZE];
        cx.read(at, &mut b);
        let mut bd = RxBd::decode(&b);
        if RX_DESC_SIZE + payload.len() > usize::from(bd.buf_size) {
            self.stats.rx.1 += 1;
            return true;
        }
        cx.write(BusAddr(u64::from(bd.addr)), &d.encode());
        cx.write(BusAddr(u64::from(bd.addr) + RX_DESC_SIZE as u64), payload);
        bd.total_pkt_size = self.rx_tag;
        cx.write(at, &bd.encode());
        self.rx_tag = next_rx_tag(self.rx_tag);
        self.rx.hw = next;
        let v = u32::from(self.rx.hw) << 16 | u32::from(self.rx.host);
        self.set(regs::RXBD_IDX_MPDUQ.offset, v);
        self.raise(regs::HISR0.offset, IMR_ROK);
        self.stats.rx.0 += 1;
        true
    }

    fn flush_backlog(&mut self, cx: &mut Ctx) {
        while let Some((d, p)) = self.backlog.pop_front() {
            if !self.try_rx(cx, d, &p) {
                self.backlog.push_front((d, p));
                break;
            }
        }
    }

    /// `BCN_WORK`: copy the beacon descriptor's packet into the TX FIFO.
    fn beacon(&mut self, cx: &mut Ctx) {
        if !self.powered || self.has(Fault::BcnStuck) {
            return;
        }
        let mut b = [0u8; TX_BD_SIZE];
        cx.read(
            BusAddr(u64::from(self.get(regs::TXBD_DESA_BCNQ.offset))),
            &mut b,
        );
        let bd = TxBd::decode(&b);
        if bd.psb_len & TXBD_OWN == 0 {
            return;
        }
        let mut d = vec![0u8; usize::from(bd.desc_len)];
        cx.read(BusAddr(u64::from(bd.desc_addr)), &mut d);
        let mut f = vec![0u8; usize::from(bd.frame_len)];
        cx.read(BusAddr(u64::from(bd.frame_addr)), &mut f);
        let page = if self.is_3081() {
            (self.get(regs::FIFOPAGE_CTRL_2.offset) & 0xfff) as usize
        } else {
            0
        };
        let at = page * 128;
        let end = at + d.len() + f.len();
        if self.fifo.len() < end {
            self.fifo.resize(end, 0);
        }
        self.fifo[at..at + d.len()].copy_from_slice(&d);
        self.fifo[at + d.len()..end].copy_from_slice(&f);
        self.stats.rsvd_pages += 1;
        if self.is_3081() {
            self.raise(regs::FIFOPAGE_CTRL_2.offset, u32::from(BIT_BCN_VALID_V1));
        } else {
            self.raise(regs::DWBCN0_CTRL.offset, BIT_BCN_VALID);
        }
    }

    /// `DDMACH0_OWN` written: copy and checksum.
    fn ddma(&mut self, ctrl: u32) {
        let mut v = ctrl;
        if v & BIT_DDMACH0_RESET_CHKSUM_STS != 0 {
            self.xor = 0;
            v &= !(BIT_DDMACH0_RESET_CHKSUM_STS | BIT_DDMACH0_CHKSUM_STS);
        }
        if v & BIT_DDMACH0_OWN != 0 {
            let src = self.get(regs::DDMA_CH0SA.offset);
            let dst = self.get(regs::DDMA_CH0DA.offset);
            let len = v & BIT_MASK_DDMACH0_DLEN;
            if v & BIT_DDMACH0_CHKSUM_CONT == 0 {
                self.xor = 0;
            }
            let from = src.wrapping_sub(ocp::TXBUF) as usize;
            for i in 0..len as usize {
                let b = self.fifo.get(from + i).copied().unwrap_or(0);
                self.mem.insert(dst + i as u32, b);
                self.xor ^= u32::from(b) << ((i % 4) * 8);
            }
            self.stats.ddma.0 += 1;
            self.stats.ddma.1 += u64::from(len);
            let bad = self.xor != 0 || self.has(Fault::FwChecksum);
            v = if bad {
                v | BIT_DDMACH0_CHKSUM_STS
            } else {
                v & !BIT_DDMACH0_CHKSUM_STS
            };
            if !self.has(Fault::DdmaStuck) {
                v &= !BIT_DDMACH0_OWN;
            }
        }
        self.set(regs::DDMA_CH0CTRL.offset, v);
    }

    // ------------------------------------------------------------------
    // Firmware
    // ------------------------------------------------------------------

    fn fire(&mut self, cx: &mut Ctx, what: Later) {
        match what {
            Later::Power { on } => {
                let bit = if on { 1 << 8 } else { 1 << 9 };
                let v = self.get(SYS_PW) & !bit;
                self.set(SYS_PW, v);
                self.powered = on;
                if on {
                    self.stats.power_ons += 1;
                    self.set8(CR, 0);
                } else {
                    self.stats.power_offs += 1;
                    self.cpu_running = false;
                    self.set(MCUFW, 0);
                }
            }
            Later::Efuse => {
                let c = self.get(regs::EFUSE_CTRL.offset);
                let addr = ((c >> BIT_SHIFT_EF_ADDR) & BIT_MASK_EF_ADDR) as usize;
                let byte = self.cfg.efuse.get(addr).copied().unwrap_or(0xff);
                self.set(
                    regs::EFUSE_CTRL.offset,
                    (c & !0xff) | u32::from(byte) | BIT_EF_FLAG,
                );
                self.stats.efuse_reads += 1;
            }
            Later::FwReady => {
                if self.has(Fault::FwHang) || self.has(Fault::FwBadKey) {
                    if self.has(Fault::FwBadKey) {
                        self.set(regs::FW_DBG7.offset, ILLEGAL_KEY_GROUP | 0x12);
                    }
                    return;
                }
                let v = self.get(MCUFW) | BIT_FW_INIT_RDY;
                self.set(MCUFW, v);
                self.cpu_running = true;
                self.feature_report();
            }
            Later::LegacyReady => {
                if self.has(Fault::FwHang) {
                    return;
                }
                let v = self.get(MCUFW) | BIT_WINTINI_RDY | BIT_RAM_DL_SEL;
                self.set(MCUFW, v);
                self.cpu_running = true;
                self.feature_report();
            }
            Later::BoxTaken(n) => {
                let v = self.get(regs::HMETFR.offset) & !(1 << n);
                self.set(regs::HMETFR.offset, v);
            }
            Later::Rx(d, p) => self.rx_packet(cx, d, p),
            Later::Cpwm(t) => {
                let c = self.get8(regs::PCIE_HCPWM.offset);
                self.set8(regs::PCIE_HCPWM.offset, (c & !BIT_RPWM_TOGGLE) | t);
            }
        }
    }

    /// A firmware asked for it (`REG_C2HEVT = C2H_HW_FEATURE_DUMP`) leaves its feature report there.
    fn feature_report(&mut self) {
        let base = regs::C2HEVT.offset;
        if self.get8(base) == h2c::c2h::HW_FEATURE_DUMP && self.cfg.chip.hw_feature_report {
            self.set8(base, h2c::c2h::HW_FEATURE_REPORT);
            self.set8(base + 1, 0);
            for (i, b) in self.cfg.hw_feature.into_iter().enumerate() {
                self.set8(base + 2 + i, b);
            }
        }
    }

    fn advance(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let now = cx.now();
        while let Some((at, _)) = self.later.front() {
            if *at > now {
                return Some(*at);
            }
            let (_, what) = self.later.pop_front()?;
            self.fire(cx, what);
        }
        None
    }

    /// The CPU enable bit went up: if the download is complete, come up.
    fn cpu_enabled(&mut self, now: Instant) {
        let v = self.get(MCUFW);
        if self.is_3081() {
            let need = BIT_FW_DW_RDY | BIT_IMEM_DW_OK | BIT_DMEM_DW_OK | BIT_CHECK_SUM_OK;
            if v & need == need && v & BIT_MCUFWDL_EN == 0 {
                self.after(now, self.cfg.fw_latency, Later::FwReady);
            }
        } else if v & BIT_MCUFWDL_RDY != 0 {
            self.after(now, self.cfg.fw_latency, Later::LegacyReady);
        }
    }

    fn h2c_box(&mut self, cx: &mut Ctx, n: u8, msg: u32) {
        let ext = self.get(regs::hmebox_ex(n).offset);
        let mut c = [0u8; 8];
        c[..4].copy_from_slice(&msg.to_le_bytes());
        c[4..].copy_from_slice(&ext.to_le_bytes());
        self.h2c_cmds.push(c);
        self.raise(regs::HMETFR.offset, 1 << n);
        let now = cx.now();
        if !self.has(Fault::BoxStuck) {
            self.after(now, self.cfg.h2c_latency, Later::BoxTaken(n));
        }
        if c[0] == h2c::cmd::QUERY_BT_MP_INFO && !self.has(Fault::NoC2h) {
            let seq = c[1] >> 4;
            let p = vec![h2c::c2h::BT_MP_INFO, 0, (seq << 4) | 1, c[2], 0x5a, 0xa5];
            let d = RxDesc {
                pkt_len: p.len() as u16,
                c2h: true,
                ..RxDesc::default()
            };
            self.after(now, self.cfg.h2c_latency * 2, Later::Rx(d, p));
        }
    }

    // ------------------------------------------------------------------
    // Register writes with side effects
    // ------------------------------------------------------------------

    fn on_write(&mut self, cx: &mut Ctx, off: usize, old: u32, v: u32) {
        let now = cx.now();
        // The 8051 download window.
        if !self.is_3081()
            && (0x1000..0x2000).contains(&off)
            && self.get(MCUFW) & BIT_MCUFWDL_EN != 0
        {
            let page = ((self.get(MCUFW) & BIT_ROM_PGE) >> BIT_SHIFT_ROM_PGE) as usize;
            let at = page * 0x1000 + (off - 0x1000);
            if self.legacy.len() < at + 4 {
                self.legacy.resize(at + 4, 0);
            }
            self.legacy[at..at + 4].copy_from_slice(&v.to_le_bytes());
            self.stats.legacy_bytes += 4;
            if !self.has(Fault::LegacyNoReport) {
                let m = self.get(MCUFW) | BIT_FWDL_CHK_RPT;
                self.set(MCUFW, m);
            }
            return;
        }
        // Write-one-to-clear status words.
        if [regs::HISR0.offset, regs::HISR1.offset, regs::HISR3.offset].contains(&off) {
            self.set(off, old & !v);
            return;
        }
        let mut v = v;
        match off {
            SYS_PW => {
                // APFM_ONMAC (0x05 bit 0), APFM_OFFMAC (bit 1)
                if v & (1 << 8) != 0 && old & (1 << 8) == 0 && !self.has(Fault::NoPower) {
                    self.after(now, self.cfg.power_latency, Later::Power { on: true });
                }
                if v & (1 << 9) != 0 && old & (1 << 9) == 0 {
                    self.after(now, self.cfg.power_latency, Later::Power { on: false });
                }
            }
            0x0000 => {
                // SYS_FUNC_EN high byte: CPU enable
                let fen = u32::from(BIT_FEN_CPUEN) << 24;
                if v & fen != 0 && old & fen == 0 {
                    self.cpu_enabled(now);
                }
                if v & fen == 0 {
                    self.cpu_running = false;
                }
            }
            o if o == regs::EFUSE_CTRL.offset => {
                if v & BIT_EF_FLAG == 0 && !self.has(Fault::EfuseStuck) {
                    self.after(now, self.cfg.efuse_latency, Later::Efuse);
                }
            }
            MCUFW => {
                // FWDL_CHK_RPT is write-one-to-clear while downloading (8051).
                if !self.is_3081() && v & BIT_FWDL_CHK_RPT != 0 && old & BIT_FWDL_CHK_RPT == 0 {
                    v &= !BIT_FWDL_CHK_RPT;
                }
            }
            o if o == regs::FIFOPAGE_CTRL_2.offset && self.is_3081() => {
                // BCN_VALID_V1 is write-one-to-clear.
                if v & u32::from(BIT_BCN_VALID_V1) != 0 {
                    v &= !u32::from(BIT_BCN_VALID_V1);
                }
            }
            o if o == regs::AUTO_LLT_V1.offset => {
                if self.is_3081() {
                    if v & u32::from(BIT_AUTO_INIT_LLT_V1) != 0 && !self.has(Fault::LltStuck) {
                        v &= !u32::from(BIT_AUTO_INIT_LLT_V1);
                    }
                } else if v & BIT_BCN_VALID != 0 {
                    v &= !BIT_BCN_VALID;
                }
            }
            o if o == regs::AUTO_LLT.offset => {
                if v & BIT_AUTO_INIT_LLT != 0 && !self.has(Fault::LltStuck) {
                    v &= !BIT_AUTO_INIT_LLT;
                }
            }
            o if o == regs::DDMA_CH0CTRL.offset => {
                self.ddma(v);
                return;
            }
            o if o == regs::LTECOEX_CTRL.offset => {
                let a = (v & 0xffff) as u16;
                if v & 0xffff_0000 == 0x800f_0000 {
                    let d = self.lte.get(&a).copied().unwrap_or(0x1234_5678);
                    self.set(regs::LTECOEX_RDATA.offset, d);
                } else if v & 0xffff_0000 == 0xc00f_0000 {
                    let d = self.get(regs::LTECOEX_WDATA.offset);
                    self.lte.insert(a, d);
                }
                v = 0;
            }
            o if (regs::HMEBOX.offset..regs::HMEBOX.offset + 16).contains(&o) => {
                self.set(off, v);
                let n = ((off - regs::HMEBOX.offset) / 4) as u8;
                self.h2c_box(cx, n, v);
                return;
            }
            0x0380 => {
                // TXBD_NUM_MGMTQ / RXBD_NUM_MPDUQ, and BCN_WORK in byte 3.
                if v & (u32::from(BIT_PCI_BCNQ_FLAG) << 24) != 0 {
                    self.set(off, v & !(u32::from(BIT_PCI_BCNQ_FLAG) << 24));
                    self.beacon(cx);
                    return;
                }
            }
            o if o == regs::TXBD_RWPTR_CLR.offset => {
                self.tx = [DevRing::default(); 8];
                self.rx = DevRing::default();
                for q in TxQueue::ALL {
                    if let Some(i) = q.idx() {
                        self.set(i, 0);
                    }
                }
                self.set(regs::RXBD_IDX_MPDUQ.offset, 0);
                self.backlog.clear();
                v = 0;
            }
            o if o == regs::H2CQ_CSR.offset => {
                if v & (BIT_CLR_H2CQ_HOST_IDX | BIT_CLR_H2CQ_HW_IDX) != 0 {
                    self.tx[TxQueue::H2c as usize] = DevRing::default();
                    self.set(regs::TXBD_IDX_H2CQ.offset, 0);
                }
                v &= !(BIT_CLR_H2CQ_HOST_IDX | BIT_CLR_H2CQ_HW_IDX);
            }
            o if o == regs::PCI_CTRL.offset => {
                if v & BIT_RST_TRXDMA_INTF != 0 {
                    self.rx_tag = 0;
                }
                v &= !BIT_RST_TRXDMA_INTF;
            }
            o if o == regs::RXBD_IDX_MPDUQ.offset => {
                self.rx.host = (v & 0xfff) as u16;
                self.set(off, u32::from(self.rx.hw) << 16 | u32::from(self.rx.host));
                self.flush_backlog(cx);
                return;
            }
            0x03d8 => {
                // PCIE_HRPWM in byte 1: the firmware acknowledges a toggle.
                let req = (v >> 8) as u8;
                if req != (old >> 8) as u8
                    || req & BIT_RPWM_TOGGLE != (old >> 8) as u8 & BIT_RPWM_TOGGLE
                {
                    self.rpwm.push(req);
                    if self.cpu_running && !self.has(Fault::CpwmSilent) {
                        self.after(
                            now,
                            self.cfg.h2c_latency,
                            Later::Cpwm(req & BIT_RPWM_TOGGLE),
                        );
                    }
                }
            }
            o if o == regs::DBI_FLAG_V1.offset => {
                let flag = (v >> 16) as u8;
                let addr = (v & u32::from(BITS_DBI_ADDR_MASK)) as u16;
                if flag & 1 != 0 {
                    let wren = (v >> 12) & 0xf;
                    let data = self.get(regs::DBI_WDATA_V1.offset);
                    for lane in 0..4u16 {
                        if wren & (1 << lane) != 0 {
                            let b = (data >> (lane * 8)) as u8;
                            self.dbi.insert(addr + lane, b);
                            self.stats.dbi.push((addr + lane, b));
                        }
                    }
                } else if flag & 2 != 0 {
                    let w =
                        (0..4u16).fold(0u32, |a, l| a | u32::from(self.dbi(addr + l)) << (l * 8));
                    self.set(regs::DBI_RDATA_V1.offset, w);
                }
                v &= 0xffff;
            }
            o if o == regs::PCIE_MIX_CFG.offset => {
                if v & BIT_MDIO_WFLAG_V1 != 0 {
                    let addr = (v & 0x1f) as u8;
                    let page = (v >> 24) as u8;
                    let data = self.get(regs::MDIO_V1.offset) as u16;
                    self.stats.mdio.push((page, addr, data));
                    v &= !BIT_MDIO_WFLAG_V1;
                }
            }
            _ => {}
        }
        self.set(off, v);
        // TX doorbells (16-bit host index writes land here as dword writes).
        for q in TxQueue::ALL {
            if q.idx() == Some(off) {
                self.tx_doorbell(cx, q, (v & 0xfff) as u16);
            }
        }
    }

    fn read_side_effects(&self, off: usize) -> u32 {
        let v = self.get(off);
        match off {
            CR if !self.powered => (v & !0xff) | u32::from(CR_POWERED_OFF),
            // 0x06 bit 1: the power-ready bit the sequences poll.
            SYS_PW => v | (1 << 17),
            o if o == regs::LTECOEX_CTRL.offset => v | LTECOEX_READY,
            o if o == regs::H2C_PKT_WRITEADDR.offset && self.has(Fault::H2cQueueMismatch) => 0x40,
            // Every reserved page is available (an idle TX FIFO).
            o if (0x230..0x244).contains(&o) && self.is_3081() => (v & 0xffff) | (v & 0xffff) << 16,
            o if o == regs::RQPN_NPQ.offset && !self.is_3081() => {
                (v & 0x00ff_00ff) | (v & 0x00ff_00ff) << 8
            }
            o if o == regs::FIFOPAGE_CTRL_2.offset && !self.is_3081() => {
                (v & !0xffff) | (self.get(regs::RQPN.offset) & 0xffff)
            }
            _ => v,
        }
    }
}

impl DwordRegs for Rtw88Model {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        self.read_side_effects(offset)
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let old = self.get(offset);
        self.on_write(cx, offset, old, value);
    }
}

impl Device for Rtw88Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.bus.guard(offset, width) {
            return v;
        }
        sim::catch_up(self, cx);
        self.read_dwords(cx, offset, width)
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.bus.accepts(offset, width) {
            return;
        }
        sim::catch_up(self, cx);
        let base = offset & !3;
        // A narrow write to a write-one-to-clear word, or to a word whose
        // other bytes have side effects, touches only its own bytes.
        let narrow_only = [
            regs::HISR0.offset,
            regs::HISR1.offset,
            regs::HISR3.offset,
            0x0380,
            regs::HMEBOX.offset,
        ];
        if width != Width::W32 && width != Width::W64 && narrow_only.contains(&base) {
            let shift = (offset & 3) * 8;
            let mask = (width.mask() as u32) << shift;
            let old = self.get(base);
            let v = ((value as u32) << shift) & mask;
            if base == 0x0380 {
                // Merge so the other halfword keeps its value, but a
                // BCN_WORK flag only fires when written.
                let merged = (old & !mask) | v;
                let merged = if offset == 0x0383 {
                    merged
                } else {
                    merged & !(u32::from(BIT_PCI_BCNQ_FLAG) << 24)
                };
                self.on_write(cx, base, old, merged);
            } else {
                self.on_write(cx, base, old, v);
            }
            return;
        }
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx)
    }

    fn irq_asserted(&self) -> bool {
        let p = |isr: usize, imr: usize| self.get(isr) & self.get(imr) != 0;
        p(regs::HISR0.offset, regs::HIMR0.offset)
            || p(regs::HISR1.offset, regs::HIMR1.offset)
            || (self.is_3081() && p(regs::HISR3.offset, regs::HIMR3.offset))
    }
}

/// The device index in a ring index register value.
#[must_use]
pub fn device_index(reg: u32) -> u16 {
    realtek::ring::hw_idx(reg)
}

#[cfg(test)]
mod tests {
    use super::*;
    use rtw88::wire::efuse::{EfuseInfo, logical_map};

    #[test]
    fn efuse_images_replay() {
        for cfg in [
            ModelConfig::rtl8822b(),
            ModelConfig::rtl8822c(),
            ModelConfig::rtl8723d(),
        ] {
            let c = cfg.chip;
            let mut log = vec![0xffu8; usize::from(c.log_efuse_size)];
            let usable = usize::from(c.phy_efuse_size - c.ptct_efuse_size);
            logical_map(&cfg.efuse, usable, &mut log).unwrap();
            let i = EfuseInfo::parse(&c.efuse, &log).unwrap();
            assert!(i.mac_valid(), "{}", c.name);
            assert_eq!(i.channel_plan, 0x20);
        }
    }
}

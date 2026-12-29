//! # halos-rtw89-model
//!
//! A software rtw89 PCIe function behind its register file, implementing
//! [`sim::Device`]:
//!
//! * power: `SYS_PW_CTRL`'s state machine (`RDY_SYSPWR` reads ready,
//!   `APFN_ONMAC`/`APFM_OFFMAC` self-clear after [`ModelConfig::power_latency`]
//!   and move `IC_PWR_STATE`), the crystal serial interface (commands
//!   complete after [`ModelConfig::xtal_latency`]), the PCIe PHY's MDIO
//!   window, the DLE managers reporting ready once enabled, `RST_BDRAM`
//!   self-clearing, the indirect CPU-local window;
//! * the WCPU: with `WCPU_FWDL_EN`, enabling the CPU raises `H2C_PATH_RDY`;
//!   the firmware header (an H2C of class FWDL) raises `FWDL_PATH_RDY`;
//!   once every announced section byte arrived the status moves to
//!   `WCPU_FW_INIT_RDY` (or a failure code, by [`Fault`]);
//! * the DMA engine: on a TX doorbell it walks the channel's descriptors
//!   from its own index to the host's, reading what the descriptors point
//!   at from bus memory; FWCMD packets are H2Cs or download parts, data
//!   packets are WD pages whose frames are echoed back on RXQ (as Wi-Fi
//!   frames) and released on RPQ (as release reports); the device index
//!   follows;
//! * a minimal firmware: H2C acks (receive and done, with a configurable
//!   return code), an echo H2C (category TEST) answered by a C2H with the
//!   same payload, the register mailbox (an echo of the H2C words), and
//!   SER: an injected error raises `HALT_C2H`; the M2/M4 messages are
//!   answered with M3/M5 unless [`Fault::SerSilent`];
//! * interrupts by the driver's [`rtw89::irq::IntrLayout`]: write-one-to-clear
//!   status words, masks, `irq_asserted`;
//! * per-chip power and boot checks, so another chip's sequence fails as
//!   it would on silicon: RTL8852C reports `RDY_SYSPWR` only with its
//!   over-current level set and boots its WCPU only with the AXI DMA on;
//!   RTL8922A runs its WLAN power FSM only once set, turns the MAC on only
//!   with both CMAC LPS-restore paths armed, mirrors the HAXI/WLAN IO
//!   enables in their status bits, boots only released from
//!   `HOLD_AFTER_RESET` with `WLANCPU_FWDL_EN` and the right ROM cut, uses
//!   the BE download bits and status codes, and fails security without the
//!   secure-boot allocation; the DLE managers report ready only clocked;
//! * surprise removal ([`Rtw89Model::vanish`]).
//!
//! The model decodes with `rtw89::wire`/`rtw89::regs` and the chip row's
//! register set; its behaviour (what a device does with them) is written
//! here, from the device's side.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(
    clippy::std_instead_of_core,
    clippy::alloc_instead_of_core,
    clippy::cast_possible_truncation,
    clippy::too_many_lines,
    clippy::many_single_char_names,
    clippy::wildcard_imports,
    clippy::needless_range_loop,
    clippy::collapsible_match
)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use hw::pci::PciId;
use hw::{BusAddr, Instant};
use realtek::ring::hw_idx;
use rtw89::chip::{ChipInfo, TxCh};
use rtw89::regs::{self, bits::*};
use rtw89::wire::bd::{
    RXBD_INFO_SIZE, Rpp, RxBdInfo, TxBd, TxStatus, decode_addr_info, decode_addr_info_v1,
    wp_info_seq,
};
use rtw89::wire::h2c::{Ack, C2hHdr, H2C_HEADER_LEN, H2cHdr};
use rtw89::wire::rxdesc::{RxDesc, RxType};
use sim::pci::ConfigBytes;
use sim::regfile::DwordRegs;
use sim::{Ctx, Device, Presence, Width};

/// Release reports per RPQ packet.
pub const RPP_PER_PACKET: usize = 8;

/// The model's BAR size (BAR2; `R_AX_INDIR_ACCESS_ENTRY` is at 0x40000).
pub const BAR_SIZE: usize = 0x10_0000;

/// A fault the firmware or device expresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The download ends in `RTW89_FWDL_CHECKSUM_FAIL`.
    FwdlChecksum,
    /// The download never completes (the status stays "ongoing").
    FwdlHang,
    /// The CPU never reports `H2C_PATH_RDY`.
    NoH2cPath,
    /// H2Cs are never acknowledged.
    NoAcks,
    /// The SER handshake is never answered (no M3/M5).
    SerSilent,
    /// The power state machine never reports `RDY_SYSPWR`.
    NoPower,
    /// The DLE managers never report ready.
    DleStuck,
}

/// What the device is and how fast it reacts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The chip row whose register set and descriptor formats the device uses.
    pub chip: &'static ChipInfo,
    /// PCI device id.
    pub device_id: u16,
    /// PCI subsystem.
    pub subsystem: PciId,
    /// The cut version in `R_AX_SYS_CFG1`.
    pub cv: u8,
    /// `APFN_ONMAC`/`APFM_OFFMAC` to self-clear.
    pub power_latency: Duration,
    /// An XTAL SI command to complete.
    pub xtal_latency: Duration,
    /// CPU enable to `H2C_PATH_RDY`, header to `FWDL_PATH_RDY`, last byte
    /// to `WCPU_FW_INIT_RDY`.
    pub fw_latency: Duration,
    /// An H2C to its C2H answer; a SER message to its answer.
    pub c2h_latency: Duration,
    /// Echo every transmitted data frame back on RXQ.
    pub loopback: bool,
    /// The return code of every done-ack.
    pub done_ack_ret: u8,
    /// The MAC is already on at attach (`R_AX_IC_PWR_STATE`), as after a
    /// warm reboot.
    pub mac_on_at_start: bool,
}

impl ModelConfig {
    /// An RTL8852BE (`10ec:b852`), cut B.
    #[must_use]
    pub fn rtl8852b() -> Self {
        Self {
            chip: &rtw89::chip::RTL8852B,
            device_id: 0xb852,
            subsystem: PciId::new(0x10ec, 0xb852),
            cv: 1,
            power_latency: Duration::from_micros(300),
            xtal_latency: Duration::from_micros(20),
            fw_latency: Duration::from_micros(500),
            c2h_latency: Duration::from_micros(50),
            loopback: true,
            done_ack_ret: 0,
            mac_on_at_start: false,
        }
    }

    /// An RTL8852AE (`10ec:8852`), cut B: the table-driven power sequence.
    #[must_use]
    pub fn rtl8852a() -> Self {
        Self {
            chip: &rtw89::chip::RTL8852A,
            device_id: 0x8852,
            subsystem: PciId::new(0x10ec, 0x8852),
            ..Self::rtl8852b()
        }
    }

    /// An RTL8851BE (`10ec:b851`).
    #[must_use]
    pub fn rtl8851b() -> Self {
        Self {
            chip: &rtw89::chip::RTL8851B,
            device_id: 0xb851,
            subsystem: PciId::new(0x10ec, 0xb851),
            ..Self::rtl8852b()
        }
    }

    /// An RTL8852CE (`10ec:c852`), cut B: the HAXI DMA layout.
    #[must_use]
    pub fn rtl8852c() -> Self {
        Self {
            chip: &rtw89::chip::RTL8852C,
            device_id: 0xc852,
            subsystem: PciId::new(0x10ec, 0xc852),
            ..Self::rtl8852b()
        }
    }

    /// An RTL8922AE (`10ec:8922`), cut B: the BE generation.
    #[must_use]
    pub fn rtl8922a() -> Self {
        Self {
            chip: &rtw89::chip::RTL8922A,
            device_id: 0x8922,
            subsystem: PciId::new(0x10ec, 0x8922),
            ..Self::rtl8852b()
        }
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::rtl8852b()
    }
}

/// Configuration space of the function: `10ec:device`, class `0x028000`
/// (network controller, other).
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    ConfigBytes::new()
        .with_id(PciId::new(hw::pci::vendor::REALTEK, cfg.device_id))
        .with_subsystem(cfg.subsystem)
        .with_class(0x02_8000)
}

/// What the WCPU is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Wcpu {
    /// Off or not downloading.
    Idle,
    /// Enabled for download, waiting for the header.
    WaitHeader,
    /// Header seen: this many section bytes still to come.
    Downloading(u64),
    /// Running firmware.
    Running,
}

/// Something that happens later.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Later {
    PowerDone { on: bool },
    XtalDone,
    H2cPathReady,
    FwdlPathReady,
    FwStatus(u8),
    C2h(Vec<u8>),
    C2hReg([u32; 4]),
    H2cRegTaken,
    HaltC2h(u32),
}

/// One of the device's rings as the registers describe it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct DevRing {
    /// Device index (`*_IDX` bits 27:16).
    hw: u16,
    /// Host index (`*_IDX` bits 11:0) as last written.
    host: u16,
    /// Next RX tag.
    tag: u16,
}

/// Counters a test can check.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Stats {
    /// H2Cs received (with header).
    pub h2c: u32,
    /// Firmware download packets received.
    pub fwdl_packets: u32,
    /// Firmware section bytes received.
    pub fwdl_bytes: u64,
    /// Data frames transmitted.
    pub tx_frames: u32,
    /// RX packets delivered.
    pub rx_packets: u32,
    /// Packets dropped because RXQ/RPQ had no free buffer.
    pub rx_dropped: u32,
    /// XTAL SI writes.
    pub xtal_writes: u32,
    /// MDIO writes.
    pub mdio_writes: u32,
    /// SER messages from the driver (`HALT_H2C`), in order.
    pub ser_messages: Vec<u32>,
    /// Register-mailbox H2Cs.
    pub h2c_regs: u32,
}

/// The device.
pub struct Rtw89Model {
    cfg: ModelConfig,
    bus: Presence,
    regs: BTreeMap<usize, u32>,
    mdio: BTreeMap<(u8, u16), u16>,
    xtal: BTreeMap<u8, u8>,
    indirect: BTreeMap<u32, u32>,
    powered: bool,
    wcpu: Wcpu,
    tx: [DevRing; 13],
    rx: [DevRing; 2],
    later: VecDeque<(Instant, Later)>,
    rxq_backlog: VecDeque<Vec<u8>>,
    rpp_pending: Vec<u8>,
    pre_m0: bool,
    faults: Vec<Fault>,
    /// What the device saw.
    pub stats: Stats,
    /// Every data frame transmitted: (channel, WD body bytes, frame bytes).
    pub transmitted: Vec<(u8, Vec<u8>, Vec<u8>)>,
    /// Every H2C (header, payload).
    pub h2cs: Vec<(H2cHdr, Vec<u8>)>,
}

impl Rtw89Model {
    /// A powered-off device.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            bus: Presence::new(BAR_SIZE),
            regs: BTreeMap::new(),
            mdio: BTreeMap::new(),
            xtal: BTreeMap::new(),
            indirect: BTreeMap::new(),
            powered: cfg.mac_on_at_start,
            wcpu: Wcpu::Idle,
            tx: [DevRing::default(); 13],
            rx: [DevRing::default(); 2],
            later: VecDeque::new(),
            rxq_backlog: VecDeque::new(),
            rpp_pending: Vec::new(),
            pre_m0: false,
            faults: Vec::new(),
            stats: Stats::default(),
            transmitted: Vec::new(),
            h2cs: Vec::new(),
            cfg,
        };
        m.set(regs::SYS_CFG1.offset, u32::from(m.cfg.cv) << 12);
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
        self.wcpu == Wcpu::Running
    }

    /// The firmware raises a system error with `code` (`R_AX_HALT_C2H`).
    pub fn raise_error(&mut self, now: Instant, code: u32) {
        self.later.push_back((now, Later::HaltC2h(code)));
    }

    /// The firmware's watchdog fires (`B_AX_WDT_TIMEOUT_INT_EN`).
    pub fn watchdog(&mut self) {
        let h = self.cfg.chip.pci.intr.halt.isr.offset;
        let v = self.get(h) | self.cfg.chip.pci.intr.wdt_timeout;
        self.set(h, v);
    }

    /// Deliver a C2H event of `cat`/`class`/`func` with `payload` on RXQ (as
    /// the firmware would on its own).
    pub fn send_c2h(&mut self, cx: &mut Ctx, cat: u8, class: u8, func: u8, payload: &[u8]) {
        let mut c = C2hHdr {
            cat,
            class,
            func,
            len: (8 + payload.len()) as u16,
        }
        .encode()
        .to_vec();
        c.extend_from_slice(payload);
        if !self.rx_packet(cx, 0, RxType::C2h, &c) {
            self.rxq_backlog.push_back(c);
        }
    }

    /// Register value as the model holds it.
    #[must_use]
    pub fn reg(&self, offset: usize) -> u32 {
        self.get(offset)
    }

    /// An XTAL SI register.
    #[must_use]
    pub fn xtal(&self, offset: u8) -> u8 {
        self.xtal.get(&offset).copied().unwrap_or(0)
    }

    /// A PCIe PHY register over MDIO (`gen2`: the Gen2 pages).
    #[must_use]
    pub fn mdio(&self, gen2: bool, addr: u16) -> u16 {
        self.mdio
            .get(&(u8::from(gen2) * 2, addr))
            .copied()
            .unwrap_or(0)
    }

    fn get(&self, offset: usize) -> u32 {
        self.regs.get(&(offset & !3)).copied().unwrap_or(0)
    }

    fn set(&mut self, offset: usize, v: u32) {
        self.regs.insert(offset & !3, v);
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

    // ------------------------------------------------------------------
    // DMA gating, from the chip row's registers
    // ------------------------------------------------------------------

    fn dma_on(&self) -> bool {
        let p = self.cfg.chip.pci;
        let io = p.dma_io_stop.reg != 0
            && self.get(p.dma_io_stop.reg as usize) & p.dma_io_stop.mask != 0;
        let trx = self.get(p.init_cfg_reg as usize) & (p.txhci_en_bit | p.rxhci_en_bit)
            == (p.txhci_en_bit | p.rxhci_en_bit);
        !io && trx
    }

    fn tx_ch_on(&self, ch: usize) -> bool {
        if !self.dma_on() {
            return false;
        }
        let p = self.cfg.chip.pci;
        let stop1 = self.get(p.dma_stop1.reg as usize);
        if self.cfg.chip.generation == rtw89::chip::Generation::Be {
            // B_BE_STOP_CHn, B_BE_STOP_WPDMA
            return stop1 & (1 << ch) == 0 && (ch == 12 || stop1 & (1 << 31) == 0);
        }
        let bit = match ch {
            12 => B_AX_STOP_CH12,
            8 => B_AX_STOP_CH8,
            9 => B_AX_STOP_CH9,
            10 | 11 => 0,
            n => B_AX_STOP_ACH0 << n,
        };
        // STOP_WPDMA stops the WD-page engine (data channels); FWCMD runs without it.
        stop1 & bit == 0 && (ch == 12 || stop1 & B_AX_STOP_WPDMA == 0)
    }

    fn ring_base(&self, a: &rtw89::chip::ChAddr) -> (u16, BusAddr) {
        let len = (self.get(a.num as usize) >> ((a.num & 2) * 8)) as u16 & 0xfff;
        let lo = u64::from(self.get(a.desa_l as usize));
        let hi = u64::from(self.get(a.desa_h as usize));
        (len, BusAddr(lo | (hi << 32)))
    }

    // ------------------------------------------------------------------
    // TX
    // ------------------------------------------------------------------

    fn tx_doorbell(&mut self, cx: &mut Ctx, ch: usize, host: u16) {
        self.tx[ch].host = host;
        if !self.tx_ch_on(ch) {
            return;
        }
        let a = self.cfg.chip.pci.dma.tx[ch];
        let (len, base) = self.ring_base(&a);
        if len < 2 {
            return;
        }
        while self.tx[ch].hw != self.tx[ch].host % len {
            let i = self.tx[ch].hw;
            let mut b = [0u8; 8];
            cx.read(BusAddr(base.0 + u64::from(i) * 8), &mut b);
            let bd = TxBd::decode(&b);
            let mut buf = vec![0u8; usize::from(bd.len)];
            cx.read(BusAddr(bd.addr), &mut buf);
            if ch == 12 {
                self.fwcmd(cx, &buf);
            } else {
                self.data_tx(cx, ch, &buf);
            }
            self.tx[ch].hw = (i + 1) % len;
        }
        self.flush_rpp(cx);
        let idx = a.idx as usize;
        let v = (self.get(idx) & 0xfff) | (u32::from(self.tx[ch].hw) << 16);
        self.set(idx, v);
    }

    fn fwcmd(&mut self, cx: &mut Ctx, pkt: &[u8]) {
        let fmt = self.cfg.chip.fwcmd;
        let dsz = fmt.size();
        if pkt.len() < dsz {
            return;
        }
        let (size, fwdl) = fmt.decode(pkt);
        let body = &pkt[dsz..(dsz + usize::from(size)).min(pkt.len())];
        let now = cx.now();
        if fwdl {
            self.stats.fwdl_packets += 1;
            self.stats.fwdl_bytes += body.len() as u64;
            if let Wcpu::Downloading(left) = self.wcpu {
                let left = left.saturating_sub(body.len() as u64);
                self.wcpu = Wcpu::Downloading(left);
                if left == 0 {
                    // RTL8922A's ROM wants its secure-boot allocation
                    // before the normal firmware (rtw89_fw_download_suit()).
                    let malloc = self.get(regs::BE_SECURE_BOOT_MALLOC_INFO.offset);
                    let st = if self.be() && malloc != BE_SECURE_BOOT_MALLOC_8922A {
                        3
                    } else if self.has(Fault::FwdlChecksum) {
                        2
                    } else if self.has(Fault::FwdlHang) {
                        1
                    } else {
                        7
                    };
                    self.after(now, self.cfg.fw_latency, Later::FwStatus(st));
                }
            }
            return;
        }
        if body.len() < H2C_HEADER_LEN {
            return;
        }
        let h = H2cHdr::decode(body[..8].try_into().unwrap_or(&[0; 8]));
        let payload = body[8..].to_vec();
        self.stats.h2c += 1;
        self.h2cs.push((h, payload.clone()));
        // The firmware header (`H2C_CAT_MAC`, `H2C_CL_MAC_FWDL`, `H2C_FUNC_MAC_FWHDR_DL`).
        if self.wcpu == Wcpu::WaitHeader && h.cat == 1 && h.class == 3 && h.func == 0 {
            if let Some(total) = header_bytes(&payload) {
                self.wcpu = Wcpu::Downloading(total);
                self.after(now, self.cfg.fw_latency, Later::FwdlPathReady);
            }
            return;
        }
        if self.wcpu != Wcpu::Running || self.has(Fault::NoAcks) {
            return;
        }
        if h.rec_ack {
            let a = Ack::Received {
                cat: h.cat,
                class: h.class,
                func: h.func,
                seq: h.seq,
            };
            self.after(now, self.cfg.c2h_latency, Later::C2h(a.encode().to_vec()));
        }
        if h.cat == 0 {
            // The echo command: a C2H of the same category with the payload.
            let mut c = C2hHdr {
                cat: 0,
                class: h.class,
                func: h.func,
                len: (8 + payload.len()) as u16,
            }
            .encode()
            .to_vec();
            c.extend_from_slice(&payload);
            self.after(now, self.cfg.c2h_latency, Later::C2h(c));
        }
        if h.done_ack {
            let a = Ack::Done {
                cat: h.cat,
                class: h.class,
                func: h.func,
                ret: self.cfg.done_ack_ret,
                seq: h.seq,
            };
            self.after(now, self.cfg.c2h_latency, Later::C2h(a.encode().to_vec()));
        }
    }

    fn data_tx(&mut self, cx: &mut Ctx, ch: usize, page: &[u8]) {
        let body_len = self.cfg.chip.txwd.body_size();
        if page.len() < body_len + 8 {
            return;
        }
        let body = page[..body_len].to_vec();
        let Some(seq) = wp_info_seq(page[body_len..body_len + 8].try_into().unwrap_or(&[0; 8]))
        else {
            return;
        };
        let mut frame = Vec::new();
        let mut at = body_len + 8;
        if self.cfg.chip.pci.rings.addr_info_v1 {
            while at + 6 <= page.len() {
                let a = decode_addr_info_v1(page[at..at + 6].try_into().unwrap_or(&[0; 6]));
                let mut b = vec![0u8; usize::from(a.len)];
                cx.read(BusAddr(a.addr), &mut b);
                frame.extend_from_slice(&b);
                at += 6;
                if a.ls {
                    break;
                }
            }
        } else if at + 8 <= page.len() {
            let a = decode_addr_info(page[at..at + 8].try_into().unwrap_or(&[0; 8]));
            let mut b = vec![0u8; usize::from(a.len)];
            cx.read(BusAddr(a.addr), &mut b);
            frame = b;
        }
        self.stats.tx_frames += 1;
        let desc = rtw89::wire::txwd::TxDesc::decode(self.cfg.chip.txwd, &body);
        self.transmitted.push((ch as u8, body, frame.clone()));
        // The release report, batched for RPQ at the end of the doorbell.
        let rpp = Rpp {
            seq,
            qsel: desc.qsel,
            status: TxStatus::Done,
            txch: ch as u8,
            mac_id: u16::from(desc.mac_id),
        };
        let r = rpp.encode(self.cfg.chip.pci.rings.rpp);
        self.rpp_pending
            .extend_from_slice(&r[..self.cfg.chip.pci.rings.rpp.size()]);
        if self.cfg.loopback {
            self.rx_packet(cx, 0, RxType::Wifi, &frame);
        }
    }

    // ------------------------------------------------------------------
    // RX
    // ------------------------------------------------------------------

    /// Put one packet (descriptor + payload) into RX channel `ch`, split
    /// over buffers if needed. `false` if the ring had no room (or DMA is
    /// off): the caller decides whether to hold it.
    fn rx_packet(&mut self, cx: &mut Ctx, ch: usize, ty: RxType, payload: &[u8]) -> bool {
        if !self.dma_on() {
            return false;
        }
        let p = self.cfg.chip.pci;
        let a = p.dma.rx[ch];
        let (len, base) = self.ring_base(&a);
        if len < 2 {
            return false;
        }
        let eq = p.rings.rx_ring_eq_is_full;
        let desc = RxDesc {
            pkt_size: payload.len() as u16,
            pkt_type: ty.bits(),
            ..RxDesc::default()
        };
        let d = desc.encode(self.cfg.chip.rxd);
        let dlen = self.cfg.chip.rxd.short_len();
        let mut bytes = d[..dlen].to_vec();
        bytes.extend_from_slice(payload);
        // Room: buffers the host has handed back.
        let free = |r: &DevRing| -> u16 {
            if eq {
                // full when hw == host
                (r.host + len - r.hw) % len
            } else {
                (r.host + len - r.hw - 1) % len
            }
        };
        let mut b = [0u8; 8];
        cx.read(base, &mut b);
        let buf_size = usize::from(u16::from_le_bytes([b[0], b[1]]));
        let per = buf_size.saturating_sub(RXBD_INFO_SIZE).max(1);
        let need = bytes.len().div_ceil(per).max(1) as u16;
        if free(&self.rx[ch]) < need {
            self.stats.rx_dropped += 1;
            return false;
        }
        for (k, chunk) in bytes.chunks(per).enumerate() {
            let i = self.rx[ch].hw;
            let mut bd = [0u8; 8];
            cx.read(BusAddr(base.0 + u64::from(i) * 8), &mut bd);
            let rb = rtw89::wire::bd::RxBd::decode(&bd);
            let tag = if self.rx[ch].tag == 0 {
                1
            } else {
                self.rx[ch].tag
            };
            self.rx[ch].tag = rtw89::wire::bd::next_rx_tag(tag);
            let info = RxBdInfo {
                fs: k == 0 && !p.rings.no_rxbd_fs,
                ls: (k + 1) * per >= bytes.len(),
                len: (RXBD_INFO_SIZE + chunk.len()) as u16,
                tag,
            };
            cx.write(BusAddr(rb.addr), &info.encode().to_le_bytes());
            cx.write(BusAddr(rb.addr + RXBD_INFO_SIZE as u64), chunk);
            self.rx[ch].hw = (i + 1) % len;
        }
        self.stats.rx_packets += 1;
        let idx = a.idx as usize;
        let v = (self.get(idx) & 0xfff) | (u32::from(self.rx[ch].hw) << 16);
        self.set(idx, v);
        let l = p.intr;
        let bits = if ch == 0 { l.rxq } else { l.rpq };
        let r = if bits.second { l.isr1.isr } else { l.isr0.isr };
        let mask = if ch == 0 {
            bits.mask & !(B_AX_RDU_INT_EN)
        } else {
            bits.mask & !(B_AX_RPQBD_FULL_INT_EN)
        };
        let mask = if mask == 0 { bits.mask } else { mask };
        let v = self.get(r.offset) | mask;
        self.set(r.offset, v);
        self.update_ind();
        true
    }

    /// Release reports go out in RPQ packets of up to [`RPP_PER_PACKET`];
    /// with no room on RPQ the firmware holds them.
    fn flush_rpp(&mut self, cx: &mut Ctx) {
        let size = self.cfg.chip.pci.rings.rpp.size();
        while !self.rpp_pending.is_empty() {
            let n = self.rpp_pending.len().min(RPP_PER_PACKET * size);
            let pkt: Vec<u8> = self.rpp_pending[..n].to_vec();
            if !self.rx_packet(cx, 1, RxType::TxRelHost, &pkt) {
                break;
            }
            self.rpp_pending.drain(..n);
        }
    }

    /// C2Hs the firmware holds while RXQ is full or DMA is off.
    fn flush_backlog(&mut self, cx: &mut Ctx) {
        while let Some(c) = self.rxq_backlog.pop_front() {
            if !self.rx_packet(cx, 0, RxType::C2h, &c) {
                self.rxq_backlog.push_front(c);
                break;
            }
        }
    }

    /// The v1/v2 indicator word follows the words it summarizes.
    fn update_ind(&mut self) {
        let l = self.cfg.chip.pci.intr;
        let Some(ind) = l.ind else { return };
        let mut v = 0;
        if self.get(l.halt.isr.offset) != 0 {
            v |= l.halt_gate;
        }
        if self.get(l.isr0.isr.offset) != 0 {
            v |= l.isr0_gate;
        }
        if self.get(l.isr1.isr.offset) != 0 {
            v |= l.isr1_gate;
        }
        self.set(ind.isr.offset, v);
    }

    // ------------------------------------------------------------------
    // Firmware events
    // ------------------------------------------------------------------

    fn fire(&mut self, cx: &mut Ctx, what: Later) {
        let fw = regs::WCPU_FW_CTRL.offset;
        match what {
            Later::PowerDone { on } => {
                let pw = regs::SYS_PW_CTRL.offset;
                let v = self.get(pw) & !(B_AX_APFN_ONMAC | B_AX_APFM_OFFMAC);
                self.set(pw, v);
                self.powered = on;
                if !on {
                    self.wcpu = Wcpu::Idle;
                }
            }
            Later::XtalDone => {
                let x = regs::WLAN_XTAL_SI_CTRL.offset;
                let v = self.get(x) & !B_AX_WL_XTAL_SI_CMD_POLL;
                self.set(x, v);
            }
            Later::H2cPathReady => {
                if self.wcpu == Wcpu::WaitHeader {
                    let bit = if self.be() {
                        B_BE_H2C_PATH_RDY
                    } else {
                        B_AX_H2C_PATH_RDY
                    };
                    let v = self.get(fw) | bit;
                    self.set(fw, v);
                }
            }
            Later::FwdlPathReady => {
                let bit = if self.be() {
                    B_BE_DLFW_PATH_RDY
                } else {
                    B_AX_FWDL_PATH_RDY
                };
                let v = self.get(fw) | bit;
                self.set(fw, v);
            }
            Later::FwStatus(s) => {
                // The model's status is the AX code; BE reports its own
                // field values (fwdl_status_map[] read backwards).
                let ok = s == 7;
                let v = if self.be() {
                    let raw = match s {
                        7 => 3,
                        2 => 4,
                        3 => 5,
                        4 => 7,
                        n => u32::from(n),
                    };
                    let mut v = (self.get(fw) & !B_BE_WCPU_FWDL_STATUS_MASK)
                        | (raw << B_BE_WCPU_FWDL_STATUS_SHIFT);
                    if ok {
                        // the WCPU took the image: its download enable drops
                        v &= !B_BE_WLANCPU_FWDL_EN;
                    }
                    v
                } else {
                    (self.get(fw) & !B_AX_WCPU_FWDL_STS_MASK) | (u32::from(s) << 5)
                };
                self.set(fw, v);
                if ok {
                    self.wcpu = Wcpu::Running;
                }
            }
            Later::C2h(c) => {
                if !self.rx_packet(cx, 0, RxType::C2h, &c) {
                    self.rxq_backlog.push_back(c);
                }
            }
            Later::C2hReg(words) => {
                for (i, w) in words.iter().enumerate() {
                    self.set(regs::C2HREG_DATA0.at(i, 4).offset, *w);
                }
                let c = regs::C2HREG_CTRL.offset;
                self.set(c, B_AX_C2HREG_TRIGGER);
            }
            Later::H2cRegTaken => {
                let c = regs::H2CREG_CTRL.offset;
                self.set(c, 0);
            }
            Later::HaltC2h(code) => {
                self.set(regs::HALT_C2H.offset, code);
                self.set(regs::HALT_C2H_CTRL.offset, 1);
                let l = self.cfg.chip.pci.intr;
                let v = self.get(l.halt.isr.offset) | l.halt_c2h;
                self.set(l.halt.isr.offset, v);
                self.update_ind();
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

    // ------------------------------------------------------------------
    // Register writes with side effects
    // ------------------------------------------------------------------

    fn on_write(&mut self, cx: &mut Ctx, off: usize, old: u32, v: u32) {
        let now = cx.now();
        let p = self.cfg.chip.pci;
        let l = p.intr;
        // Write-one-to-clear status words.
        for r in [
            Some(l.halt.isr),
            Some(l.isr0.isr),
            Some(l.isr1.isr),
            l.ind.map(|i| i.isr),
        ]
        .into_iter()
        .flatten()
        {
            if off == r.offset {
                self.set(off, old & !v);
                self.update_ind();
                return;
            }
        }
        // TX doorbells.
        for ch in 0..13 {
            if p.rings.tx_dma_ch_mask & (1 << ch) != 0 || p.dma.tx[ch].idx as usize != off {
                continue;
            }
            self.set(off, (old & !0xfff) | (v & 0xfff));
            self.tx_doorbell(cx, ch, (v & 0xfff) as u16);
            return;
        }
        // RX host indexes.
        for ch in 0..2 {
            if p.dma.rx[ch].idx as usize == off {
                self.rx[ch].host = (v & 0xfff) as u16;
                self.set(off, (old & !0xfff) | (v & 0xfff));
                if ch == 0 {
                    self.flush_backlog(cx);
                } else {
                    self.flush_rpp(cx);
                }
                return;
            }
        }
        self.set(off, v);
        match off {
            o if o == regs::SYS_PW_CTRL.offset => {
                let v = v | B_AX_RDY_SYSPWR;
                let v = if self.has(Fault::NoPower) {
                    v & !B_AX_RDY_SYSPWR
                } else {
                    v
                };
                self.set(o, v);
                // RTL8922A's power state machine only turns the MAC on with
                // both CMAC LPS restore paths armed (rtw8922a_pwr_on_func()
                // sets them between EN_WLON and APFN_ONMAC); otherwise
                // APFN_ONMAC never self-clears.
                let armed = !self.be()
                    || self.get(regs::BE_WLRESUME_CTRL.offset)
                        & (B_BE_LPSROP_CMAC0 | B_BE_LPSROP_CMAC1)
                        == (B_BE_LPSROP_CMAC0 | B_BE_LPSROP_CMAC1);
                if v & B_AX_APFN_ONMAC != 0 && old & B_AX_APFN_ONMAC == 0 && armed {
                    self.after(now, self.cfg.power_latency, Later::PowerDone { on: true });
                }
                if v & B_AX_APFM_OFFMAC != 0 && old & B_AX_APFM_OFFMAC == 0 {
                    self.after(now, self.cfg.power_latency, Later::PowerDone { on: false });
                }
            }
            o if o == regs::WLAN_XTAL_SI_CTRL.offset => {
                if v & B_AX_WL_XTAL_SI_CMD_POLL != 0 {
                    let addr = (v & 0xff) as u8;
                    let data = ((v >> 8) & 0xff) as u8;
                    let mask = ((v >> 16) & 0xff) as u8;
                    let cur = self.xtal(addr);
                    self.xtal.insert(addr, (cur & !mask) | (data & mask));
                    self.stats.xtal_writes += 1;
                    self.after(now, self.cfg.xtal_latency, Later::XtalDone);
                }
            }
            o if o == regs::MDIO_CFG.offset & !3 => {
                let cfg = v as u16;
                let addr = cfg & B_AX_MDIO_ADDR_MASK;
                let page = ((cfg & B_AX_MDIO_PHY_ADDR_MASK) >> 12) as u8;
                let page_addr = if page & 1 == 1 { addr | 0x20 } else { addr };
                let gen_page = page & 2;
                if cfg & B_AX_MDIO_WFLAG != 0 {
                    let data = self.get(regs::MDIO_WDATA.offset) as u16;
                    self.mdio.insert((gen_page, page_addr), data);
                    self.stats.mdio_writes += 1;
                }
                if cfg & B_AX_MDIO_RFLAG != 0 {
                    let data = self.mdio.get(&(gen_page, page_addr)).copied().unwrap_or(0);
                    let w = (self.get(regs::MDIO_WDATA.offset) & 0xffff) | (u32::from(data) << 16);
                    self.set(regs::MDIO_WDATA.offset, w);
                }
                self.set(o, v & !u32::from(B_AX_MDIO_WFLAG | B_AX_MDIO_RFLAG));
            }
            o if self.be() && o == p.init_cfg_reg as usize => {
                // SET_BDRAM_BOUND self-clears and restarts the device's indexes.
                self.set(o, v & !B_BE_SET_BDRAM_BOUND);
                if v & B_BE_SET_BDRAM_BOUND != 0 {
                    self.tx = [DevRing::default(); 13];
                    for r in &mut self.rx {
                        r.hw = 0;
                    }
                }
                self.flush_backlog(cx);
            }
            o if self.be() && o == regs::BE_TXBD_RWPTR_CLR1.offset => {
                for ch in 0..13 {
                    if v & (1 << ch) != 0 {
                        self.tx[ch] = DevRing::default();
                    }
                }
                self.set(o, 0);
            }
            o if o == regs::PCIE_INIT_CFG1.offset && p.init_cfg_reg as usize == o => {
                self.set(o, v & !B_AX_RST_BDRAM);
                if v & B_AX_RST_BDRAM != 0 {
                    // The BD RAM reset clears the device's ring indexes.
                    self.tx = [DevRing::default(); 13];
                    for r in &mut self.rx {
                        r.hw = 0;
                    }
                }
                self.flush_backlog(cx);
            }
            o if o == regs::TXBD_RWPTR_CLR1.offset => {
                for ch in 0..10 {
                    if v & (1 << ch) != 0 {
                        self.tx[ch] = DevRing::default();
                    }
                }
                if v & B_AX_CLR_CH12_IDX != 0 {
                    self.tx[12] = DevRing::default();
                }
                self.set(o, 0);
            }
            o if o == p.txbd_rwptr_clr2_reg as usize && o != 0 => {
                if v & B_AX_CLR_CH10_IDX != 0 {
                    self.tx[10] = DevRing::default();
                }
                if v & B_AX_CLR_CH11_IDX != 0 {
                    self.tx[11] = DevRing::default();
                }
                self.set(o, 0);
            }
            o if o == p.rxbd_rwptr_clr_reg as usize && o != 0 => {
                if v & B_AX_CLR_RXQ_IDX != 0 {
                    self.rx[0] = DevRing::default();
                }
                if v & B_AX_CLR_RPQ_IDX != 0 {
                    self.rx[1] = DevRing::default();
                }
                self.set(o, 0);
            }
            o if o == regs::PLATFORM_ENABLE.offset => {
                if v & B_AX_WCPU_EN != 0 && old & B_AX_WCPU_EN == 0 {
                    if self.wcpu_boots(v) {
                        self.wcpu = Wcpu::WaitHeader;
                        if !self.has(Fault::NoH2cPath) {
                            self.after(now, self.cfg.fw_latency, Later::H2cPathReady);
                        }
                    }
                } else if v & B_AX_WCPU_EN == 0 && old & B_AX_WCPU_EN != 0 {
                    self.wcpu = Wcpu::Idle;
                }
            }
            o if o == regs::FILTER_MODEL_ADDR.offset => {}
            o if o == regs::INDIR_ACCESS_ENTRY.offset => {
                let a = self.get(regs::FILTER_MODEL_ADDR.offset);
                self.indirect.insert(a, v);
            }
            o if o == regs::HALT_H2C_CTRL.offset => {
                if v & B_AX_HALT_H2C_TRIGGER != 0 {
                    let msg = self.get(regs::HALT_H2C.offset);
                    self.stats.ser_messages.push(msg);
                    self.set(o, 0);
                    if msg == 0x000a {
                        self.pre_m0 = true;
                    }
                    if !self.has(Fault::SerSilent) {
                        let answer = match msg {
                            0x0001 => Some(0x1001), // M2 → M3
                            0x0002 => Some(0x1002), // M4 → M5
                            0x000a => Some(0x1000), // post-M0 → M1
                            _ => None,
                        };
                        if let Some(a) = answer {
                            self.after(now, self.cfg.c2h_latency, Later::HaltC2h(a));
                        }
                    }
                }
            }
            o if o == regs::HALT_H2C.offset => {
                // After a pre-M0, M2 and M4 come without a trigger (`prehandle_l1`).
                if self.pre_m0 && matches!(v, 0x0001 | 0x0002) {
                    self.stats.ser_messages.push(v);
                    if !self.has(Fault::SerSilent) {
                        let a = if v == 1 { 0x1001 } else { 0x1002 };
                        self.after(now, self.cfg.c2h_latency, Later::HaltC2h(a));
                    }
                }
            }
            o if o == regs::H2CREG_CTRL.offset => {
                if v & B_AX_H2CREG_TRIGGER != 0 {
                    self.stats.h2c_regs += 1;
                    let mut w = [0u32; 4];
                    for (i, x) in w.iter_mut().enumerate() {
                        *x = self.get(regs::H2CREG_DATA0.at(i, 4).offset);
                    }
                    self.after(now, self.cfg.c2h_latency, Later::H2cRegTaken);
                    if self.wcpu == Wcpu::Running {
                        self.after(now, self.cfg.c2h_latency, Later::C2hReg(w));
                    }
                }
            }
            _ => {}
        }
    }

    fn be(&self) -> bool {
        self.cfg.chip.generation == rtw89::chip::Generation::Be
    }

    /// Does raising `WCPU_EN` (with `PLATFORM_ENABLE` now `pe`) start the
    /// ROM in download mode? AX: `WCPU_FWDL_EN` (bit 0) set, and on
    /// RTL8852C the AXI DMA its `dmac_func_pre_en` turns on. BE: not held
    /// in reset (`HOLD_AFTER_RESET`), `WLANCPU_FWDL_EN` (bit 9) set, and the
    /// ROM cut the host wrote is the part's (`cv + 1`).
    fn wcpu_boots(&self, pe: u32) -> bool {
        let fw = self.get(regs::WCPU_FW_CTRL.offset);
        if self.be() {
            let cut = (fw & B_BE_WCPU_ROM_CUT_VAL_MASK) >> 4;
            pe & B_BE_HOLD_AFTER_RESET == 0
                && fw & B_BE_WLANCPU_FWDL_EN != 0
                && cut == u32::from(self.cfg.cv) + 1
        } else if self.cfg.chip.id == rtw89::chip::ChipId::Rtl8852C {
            fw & B_AX_WCPU_FWDL_EN != 0 && pe & B_AX_AXIDMA_EN != 0
        } else {
            fw & B_AX_WCPU_FWDL_EN != 0
        }
    }

    fn read_side_effects(&self, off: usize) -> u32 {
        let v = self.get(off);
        match off {
            o if o == regs::SYS_PW_CTRL.offset => {
                // RTL8852C reports the system power ready only with the
                // over-current level its power function programs (OCP_L1 = 7)
                // right before the poll.
                let ocp = self.cfg.chip.id != rtw89::chip::ChipId::Rtl8852C
                    || self.get(regs::SPS_DIG_ON_CTRL0.offset) & B_AX_OCP_L1_MASK
                        == B_AX_OCP_L1_MASK;
                if ocp && !self.has(Fault::NoPower) {
                    v | B_AX_RDY_SYSPWR
                } else {
                    v & !B_AX_RDY_SYSPWR
                }
            }
            o if self.be() && o == regs::HCI_OPT_CTRL.offset => {
                // The HAXI and WLAN IO paths follow their enables while the
                // MAC is powered; no backup/restore is ever in progress.
                let mut v = v & !(B_BE_HAXIDMA_IO_ST
                    | B_BE_HAXIDMA_BACKUP_RESTORE_ST
                    | B_BE_HCI_WLAN_IO_ST);
                if self.powered && v & B_BE_HAXIDMA_IO_EN != 0 {
                    v |= B_BE_HAXIDMA_IO_ST;
                }
                if self.powered && v & B_BE_HCI_WLAN_IO_EN != 0 {
                    v |= B_BE_HCI_WLAN_IO_ST;
                }
                v
            }
            o if self.be() && o == regs::BE_SYSON_FSM_MON.offset => {
                // The WLAN FSM sits busy (state 1) until the host sets it.
                if v & WLAN_FSM_SET != 0 {
                    v & !WLAN_FSM_STATE_MASK
                } else {
                    (v & !WLAN_FSM_STATE_MASK) | 1
                }
            }
            o if o == regs::IC_PWR_STATE.offset => {
                (v & !B_AX_WLMAC_PWR_STE_MASK) | if self.powered { MAC_AX_MAC_ON << 8 } else { 0 }
            }
            o if o == regs::WDE_INI_STATUS.offset || o == regs::PLE_INI_STATUS.offset => {
                let bit = if o == regs::WDE_INI_STATUS.offset {
                    B_AX_DLE_WDE_EN
                } else {
                    B_AX_DLE_PLE_EN
                };
                // A manager comes up enabled and clocked (dle_clk_en_ax/_be()).
                let clk = if o == regs::WDE_INI_STATUS.offset {
                    B_AX_DLE_WDE_CLK_EN
                } else {
                    B_AX_DLE_PLE_CLK_EN
                };
                if self.get(regs::DMAC_FUNC_EN.offset) & bit != 0
                    && self.get(regs::DMAC_CLK_EN.offset) & clk != 0
                    && !self.has(Fault::DleStuck)
                {
                    MGN_INI_RDY
                } else {
                    0
                }
            }
            o if o == regs::INDIR_ACCESS_ENTRY.offset => {
                let a = self.get(regs::FILTER_MODEL_ADDR.offset);
                self.indirect.get(&a).copied().unwrap_or(0)
            }
            _ => v,
        }
    }
}

/// The section bytes a downloaded firmware header announces: its own
/// decode of `struct rtw89_fw_hdr` (v0: 32 bytes + 16 per section, `SEC_NUM`
/// in w6 15:8) or `_v1` (48 bytes), `SEC_SIZE` (23:0) plus 8 with `CHECKSUM` (bit 28).
fn header_bytes(h: &[u8]) -> Option<u64> {
    let w = |i: usize| {
        h.get(4 * i..4 * i + 4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    };
    let ver = w(3)? >> 24;
    let base = match ver {
        0 => 32,
        1 => 48,
        _ => return None,
    };
    let n = (w(6)? >> 8) & 0xff;
    let mut total = 0u64;
    for i in 0..n as usize {
        let w1 = u32::from_le_bytes(
            h.get(base + i * 16 + 4..base + i * 16 + 8)?
                .try_into()
                .ok()?,
        );
        total += u64::from(w1 & 0xff_ffff) + if w1 & (1 << 28) != 0 { 8 } else { 0 };
    }
    Some(total)
}

impl DwordRegs for Rtw89Model {
    fn read_dword(&mut self, _cx: &mut Ctx, offset: usize) -> u32 {
        self.read_side_effects(offset)
    }

    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        let old = self.get(offset);
        self.on_write(cx, offset, old, value);
    }
}

impl Device for Rtw89Model {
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
        // A narrow write to a write-one-to-clear status word clears only its bytes.
        let l = self.cfg.chip.pci.intr;
        let base = offset & !3;
        let is_status = [
            Some(l.halt.isr),
            Some(l.isr0.isr),
            Some(l.isr1.isr),
            l.ind.map(|i| i.isr),
        ]
        .into_iter()
        .flatten()
        .any(|r| r.offset == base);
        if is_status && width != Width::W32 {
            let shift = (offset & 3) * 8;
            let v = ((value & width.mask()) << shift) as u32;
            let old = self.get(base);
            self.on_write(cx, base, old, v);
            return;
        }
        self.write_dwords(cx, offset, width, value);
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.advance(cx)
    }

    fn irq_asserted(&self) -> bool {
        let l = self.cfg.chip.pci.intr;
        let pend = |r: rtw89::irq::IsrReg| self.get(r.isr.offset) & self.get(r.imr.offset) != 0;
        let any = pend(l.halt) || pend(l.isr0) || pend(l.isr1);
        match l.ind {
            Some(ind) => any && self.get(ind.imr.offset) != 0,
            None => any,
        }
    }
}

/// A firmware suit in the v0 header format, built here from the
/// `struct rtw89_fw_hdr` layout (independently of the driver's encoder):
/// `sections` are (type, download address, bytes, checksum flag).
#[must_use]
pub fn firmware_v0(version: (u8, u8, u8, u8), sections: &[(u8, u32, Vec<u8>, bool)]) -> Vec<u8> {
    let n = sections.len();
    let mut out = vec![0u8; 32 + 16 * n];
    let w1 = u32::from_le_bytes([version.0, version.1, version.2, version.3]);
    out[4..8].copy_from_slice(&w1.to_le_bytes());
    out[8..12].copy_from_slice(&0xc0ff_ee00u32.to_le_bytes());
    out[16..20].copy_from_slice(&(0x0c_u32 | 25 << 8).to_le_bytes());
    out[20..24].copy_from_slice(&2025u32.to_le_bytes());
    out[24..28].copy_from_slice(&((n as u32) << 8).to_le_bytes());
    out[28..32].copy_from_slice(&(7u32 << 24).to_le_bytes());
    for (i, (ty, addr, bytes, csum)) in sections.iter().enumerate() {
        let at = 32 + 16 * i;
        let size = bytes.len() as u32 - if *csum { 8 } else { 0 };
        out[at..at + 4].copy_from_slice(&addr.to_le_bytes());
        let w1 = size | u32::from(*ty) << 24 | if *csum { 1 << 28 } else { 0 };
        out[at + 4..at + 8].copy_from_slice(&w1.to_le_bytes());
    }
    for (_, _, bytes, _) in sections {
        out.extend_from_slice(bytes);
    }
    out
}

/// A firmware suit in the v1 header format (`struct rtw89_fw_hdr_v1`, as
/// the BE parts ship): 48 bytes, `PART_SIZE` in w7 (15:0), then the same
/// 16-byte section headers as v0.
#[must_use]
pub fn firmware_v1(
    version: (u8, u8, u8, u8),
    part_size: u16,
    sections: &[(u8, u32, Vec<u8>, bool)],
) -> Vec<u8> {
    let n = sections.len();
    let mut out = vec![0u8; 48 + 16 * n];
    let w1 = u32::from_le_bytes([version.0, version.1, version.2, version.3]);
    out[4..8].copy_from_slice(&w1.to_le_bytes());
    out[8..12].copy_from_slice(&0x0bad_cafeu32.to_le_bytes());
    out[12..16].copy_from_slice(&(1u32 << 24).to_le_bytes());
    out[16..20].copy_from_slice(&(0x0c_u32 | 12 << 8).to_le_bytes());
    out[20..24].copy_from_slice(&2026u32.to_le_bytes());
    out[24..28].copy_from_slice(&((n as u32) << 8).to_le_bytes());
    out[28..32].copy_from_slice(&u32::from(part_size).to_le_bytes());
    for (i, (ty, addr, bytes, csum)) in sections.iter().enumerate() {
        let at = 48 + 16 * i;
        let size = bytes.len() as u32 - if *csum { 8 } else { 0 };
        out[at..at + 4].copy_from_slice(&addr.to_le_bytes());
        let w1 = size | u32::from(*ty) << 24 | if *csum { 1 << 28 } else { 0 };
        out[at + 4..at + 8].copy_from_slice(&w1.to_le_bytes());
    }
    for (_, _, bytes, _) in sections {
        out.extend_from_slice(bytes);
    }
    out
}

/// The test firmware in the form `chip` downloads: [`test_firmware`] for
/// AX; for BE the same sections in a v1 header with a 2000-byte
/// `PART_SIZE`.
#[must_use]
pub fn test_firmware_for(chip: &ChipInfo) -> Vec<u8> {
    if chip.generation == rtw89::chip::Generation::Be {
        let a: Vec<u8> = (0..5000u32).map(|i| (i * 7) as u8).collect();
        let b: Vec<u8> = (0..1024u32).map(|i| (i ^ 0x5a) as u8).collect();
        let c: Vec<u8> = (0..300u32).map(|i| i as u8).collect();
        firmware_v1(
            (0, 35, 54, 0),
            2000,
            &[
                (5, 0x2000_0000, a, false),
                (6, 0x0010_0000, b, true),
                (7, 0x0020_0000, c, false),
            ],
        )
    } else {
        test_firmware()
    }
}

/// A multi-firmware container (`struct rtw89_mfw_hdr`) holding `suits`
/// as (cut, type, suit).
#[must_use]
pub fn container(suits: &[(u8, u8, Vec<u8>)]) -> Vec<u8> {
    let mut out = vec![0u8; 16 + 16 * suits.len()];
    out[0] = 0xff;
    out[1] = suits.len() as u8;
    let mut shift = out.len();
    for (i, (cv, ty, s)) in suits.iter().enumerate() {
        let at = 16 + 16 * i;
        out[at] = *cv;
        out[at + 1] = *ty;
        out[at + 4..at + 8].copy_from_slice(&(shift as u32).to_le_bytes());
        out[at + 8..at + 12].copy_from_slice(&(s.len() as u32).to_le_bytes());
        shift += s.len();
    }
    for (_, _, s) in suits {
        out.extend_from_slice(s);
    }
    out
}

/// A small test firmware: three sections (one with a checksum), several
/// download parts long.
#[must_use]
pub fn test_firmware() -> Vec<u8> {
    let a: Vec<u8> = (0..5000u32).map(|i| (i * 7) as u8).collect();
    let b: Vec<u8> = (0..1024u32).map(|i| (i ^ 0x5a) as u8).collect();
    let c: Vec<u8> = (0..300u32).map(|i| i as u8).collect();
    firmware_v0(
        (0, 29, 41, 2),
        &[
            (5, 0x2000_0000, a, false),
            (6, 0x0010_0000, b, true),
            (7, 0x0020_0000, c, false),
        ],
    )
}

/// The ring index register of TX channel `ch` on `chip`.
#[must_use]
pub fn tx_idx(chip: &ChipInfo, ch: TxCh) -> usize {
    chip.pci.dma.tx[ch.index()].idx as usize
}

/// The device index in a ring index register value.
#[must_use]
pub fn device_index(reg: u32) -> u16 {
    hw_idx(reg)
}

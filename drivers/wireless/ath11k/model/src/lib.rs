//! # pure-ath11k-model
//!
//! A software Qualcomm ath11k/ath12k PCIe function implementing
//! [`sim::Device`], written from the device's side:
//!
//! * BAR0 with the register window: window 1 shows the SoC page the
//!   window register selects, windows 2 and 3 the static pages; the PCIe
//!   glue registers (`PCIE_SOC_GLOBAL_RESET`, which clears the window
//!   register, `PCIE_SOC_WAKE_PCIE_LOCAL_REG`, `TCSR_SOC_HW_VERSION`), and
//!   a sparse SoC register file behind the windows (`PCIE_PCIE_PARF_LTSSM`,
//!   the PHY registers, `TCSR_SOC_HW_SUB_VER`, `WLAON_*`);
//! * the MHI block at BAR offset 0, served by `mhi_model::MhiEngine`
//!   (PBL → BHI → SBL → BHIe → mission mode, command and transfer rings);
//! * a WLFW firmware on the MHI `IPCR` channels ([`Wlfw`]): QRTR `HELLO`
//!   and `NEW_SERVER`, answers to every QMI request, the shadow-register
//!   list taken from `WLAN_CFG`, and `FW_READY` after `WLAN_MODE`;
//! * the Copy Engines: SRNG rings programmed through their R0 registers,
//!   head/tail pointers moved through R2 registers or the shadow
//!   registers, source descriptors consumed (payload read by DMA, the tail
//!   pointer written back to the host's pointer word), receive buffers
//!   filled with status descriptors;
//! * an HTC/WMI target ([`Target`]): `READY` once the firmware is up,
//!   service connects, `SETUP_COMPLETE`, WMI `SERVICE_READY`, a `READY`
//!   event for `WMI_INIT_CMDID`, every other WMI command echoed back as an
//!   event with a credit report, and an echo on the HTT endpoint;
//! * faults ([`Fault`], [`Ath11kModel::inject`]) and surprise removal
//!   ([`Ath11kModel::vanish`]).
//!
//! The model decodes with `ath11k::regs`/`ath11k::wire` and the chip table;
//! the behaviour is written here.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use ath11k::quirks::{Chip, HwRev, chip};
use ath11k::regs::{self, WINDOW_RANGE_MASK, WINDOW_START, soc};
use ath11k::wire::ce::{DstDesc, SrcDesc, StatusDesc};
use ath11k::wire::htc::{self, ConnectResponse, ConnectService, Frame, Header, Ready, svc};
use ath11k::wire::qmi::{self as q, Message};
use ath11k::wire::qrtr::{self, Addr, Server, ty};
use ath11k::wire::wmi::{self, ReadyEvent};
use hw::pci::{PciId, vendor};
use hw::{BusAddr, Instant};
use mhi::Ee;
use mhi_model::{Downlink, Firmware, MhiEngine};
use sim::pci::ConfigBytes;
use sim::{Ctx, Device, Presence, Width};

/// What the chip is and how it behaves.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// The chip row.
    pub rev: HwRev,
    /// PCI device id.
    pub device_id: u16,
    /// `TCSR_SOC_HW_VERSION` (major in 11..8, minor in 7..0).
    pub soc_version: u32,
    /// `TCSR_SOC_HW_SUB_VER`.
    pub sub_version: u32,
    /// The MHI engine (layout, images, latencies).
    pub mhi: mhi_model::ModelConfig,
    /// From `WLAN_MODE` to `FW_READY`.
    pub fw_ready_latency: Duration,
    /// HTC `READY`'s credit count.
    pub credits: u16,
    /// HTC `READY`'s credit size.
    pub credit_size: u16,
    /// The MAC address in the WMI ready event.
    pub mac: [u8; 6],
}

impl ModelConfig {
    /// A QCA6390 hw2.0 with default latencies.
    #[must_use]
    pub fn qca6390() -> Self {
        Self::for_rev(HwRev::Qca6390Hw20)
    }

    /// A chip of revision `rev`.
    #[must_use]
    pub fn for_rev(rev: HwRev) -> Self {
        use ath11k::quirks::device;
        let (device_id, soc_version, sub_version, mission) = match rev {
            HwRev::Qca6390Hw20 => (device::QCA6390, 0x200, 0, Ee::AMSS),
            HwRev::Qcn9074Hw10 => (device::QCN9074, 0x100, 0, Ee::AMSS),
            HwRev::Wcn6855Hw20 => (device::WCN6855, 0x201, 0, Ee::AMSS),
            HwRev::Wcn6855Hw21 => (device::WCN6855, 0x210, 0x0019_0000, Ee::AMSS),
            HwRev::Qca2066Hw21 => (device::WCN6855, 0x210, 0x1019_a0e1, Ee::AMSS),
            HwRev::Qca6698aqHw21 => (device::WCN6855, 0x211, 0x001e_60e1, Ee::AMSS),
            HwRev::Wcn7850Hw20 => (device::WCN7850, 0x200, 0, Ee::AMSS),
            HwRev::Qcn9274Hw10 => (device::QCN9274, 0x100, 0, Ee::AMSS),
            HwRev::Qcn9274Hw20 => (device::QCN9274, 0x200, 0, Ee::AMSS),
            HwRev::Ipq8074 => (0, 0, 0, Ee::AMSS),
        };
        Self {
            rev,
            device_id,
            soc_version,
            sub_version,
            // BHI below TCSR_SOC_HW_VERSION (0x224), BHIe where Linux's
            // PCIE_TXVECDB (0x360) says it is.
            mhi: mhi_model::ModelConfig {
                mission_ee: mission,
                bhi_off: 0x100,
                ..mhi_model::ModelConfig::default()
            },
            fw_ready_latency: Duration::from_micros(300),
            credits: 4,
            credit_size: 2048,
            mac: [0x00, 0x03, 0x7f, 0x11, 0x22, 0x33],
        }
    }

    /// The chip row.
    #[must_use]
    pub fn chip(&self) -> &'static Chip {
        chip(self.rev)
    }
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self::qca6390()
    }
}

/// The function's configuration space: the id, a PCIe capability (link
/// control for ASPM) and an MSI capability.
#[must_use]
pub fn pci_config(cfg: &ModelConfig) -> ConfigBytes {
    let mut c = ConfigBytes::new()
        .with_id(PciId::new(vendor::QCOM, cfg.device_id))
        .with_class(0x02_8000);
    // PCI_CAP_ID_EXP v2 with ASPM L0s|L1 enabled in LNKCTL.
    let mut exp = [0u8; 0x3a];
    exp[0] = 0x02;
    exp[0x10 - 2] = 0x03;
    c.add_capability(hw::pci::PCI_CAP_ID_EXP, 0x3c, &exp);
    c.add_capability(hw::pci::PCI_CAP_ID_MSI, 0x18, &[0x8a, 0x00]);
    c
}

// ---------------------------------------------------------------------
// The WLFW firmware on the IPCR channels.
// ---------------------------------------------------------------------

/// `IPCR` uplink channel.
pub const IPCR_UL: u32 = 20;
/// `IPCR` downlink channel.
pub const IPCR_DL: u32 = 21;
/// The firmware's QRTR node.
pub const FW_NODE: u32 = 3;
/// The WLFW server's port.
pub const WLFW_PORT: u32 = 0x10;

/// The WLAN firmware's QMI service, as far as bring-up needs it.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Wlfw {
    /// `qmi_service_ins_id` it announces.
    pub instance: u8,
    started: [bool; 2],
    announced: bool,
    /// Every request seen, by message id.
    pub requests: Vec<u16>,
    /// The shadow registers `WLAN_CFG` assigned.
    pub shadow: Vec<u32>,
    /// The target CE pipes `WLAN_CFG` carried.
    pub pipes: usize,
    /// `WLAN_MODE` asked for normal mode at this time (`FW_READY` follows).
    mode_at: Option<Instant>,
    ready_after: Duration,
    /// `FW_READY` was sent.
    pub ready: bool,
    /// Refuse requests with this message id (result 1, error 0x4f).
    pub refuse: Option<u16>,
}

impl Wlfw {
    fn dl(dl: &mut Downlink, h: qrtr::Header, payload: &[u8]) {
        let mut out = vec![0u8; qrtr::HDR_LEN + payload.len() + 4];
        let n = qrtr::build(&mut out, &h, payload).expect("room");
        out.truncate(n);
        dl.push(IPCR_DL, out);
    }

    fn host() -> Addr {
        Addr {
            node: ath11k::qmi::HOST_NODE,
            port: ath11k::qmi::HOST_PORT,
        }
    }

    fn send_qmi(dl: &mut Downlink, ty_: u8, txn: u16, msg: u16, ok: bool) {
        let mut b = [0u8; 32];
        let mut w = q::Writer::new(&mut b, ty_, txn, msg);
        if ty_ == q::QMI_RESPONSE {
            let r: &[u8] = if ok { &[0, 0, 0, 0] } else { &[1, 0, 0x4f, 0] };
            w.tlv(q::RESULT_TLV, &[r]);
        }
        let n = w.finish().expect("room");
        let h = qrtr::Header {
            ty: ty::DATA,
            src: Addr {
                node: FW_NODE,
                port: WLFW_PORT,
            },
            confirm_rx: false,
            size: 0,
            dst: Self::host(),
        };
        Self::dl(dl, h, &b[..n]);
    }

    fn announce(&mut self, dl: &mut Downlink) {
        if self.announced || !self.started.iter().all(|&s| s) {
            return;
        }
        self.announced = true;
        let ctrl = Addr {
            node: FW_NODE,
            port: qrtr::PORT_CTRL,
        };
        let mut hello = [0u8; qrtr::CTRL_LEN];
        hello[..4].copy_from_slice(&ty::HELLO.to_le_bytes());
        Self::dl(
            dl,
            qrtr::Header {
                ty: ty::HELLO,
                src: ctrl,
                confirm_rx: false,
                size: 0,
                dst: Addr {
                    node: qrtr::NODE_BCAST,
                    port: qrtr::PORT_CTRL,
                },
            },
            &hello,
        );
        let s = Server {
            cmd: ty::NEW_SERVER,
            service: q::QMI_SERVICE_ID_WLFW,
            instance: qrtr::wlfw_instance(self.instance),
            node: FW_NODE,
            port: WLFW_PORT,
        };
        Self::dl(
            dl,
            qrtr::Header {
                ty: ty::NEW_SERVER,
                src: ctrl,
                confirm_rx: false,
                size: 0,
                dst: Addr {
                    node: qrtr::NODE_BCAST,
                    port: qrtr::PORT_CTRL,
                },
            },
            &s.encode(),
        );
    }
}

impl Firmware for Wlfw {
    fn on_start(&mut self, chan: u32, dl: &mut Downlink) {
        if chan == IPCR_UL {
            // A (re)started uplink is a new host session: a new name
            // service exchange and a new boot to FW_READY.
            self.started = [true, false];
            self.announced = false;
            self.ready = false;
            self.mode_at = None;
        }
        if chan == IPCR_DL {
            self.started[1] = true;
        }
        self.announce(dl);
    }

    fn on_ul(&mut self, chan: u32, bytes: &[u8], dl: &mut Downlink) {
        if chan != IPCR_UL {
            return;
        }
        let Ok((h, payload)) = qrtr::Header::parse(bytes) else {
            return;
        };
        if h.ty != ty::DATA || h.dst.port != WLFW_PORT {
            return;
        }
        let Ok(m) = Message::parse(payload) else {
            return;
        };
        if m.hdr.ty != q::QMI_REQUEST {
            return;
        }
        self.requests.push(m.hdr.msg);
        let ok = self.refuse != Some(m.hdr.msg);
        match m.hdr.msg {
            q::msg::WLAN_CFG => {
                if let Ok(Some(v)) = m.tlv(0x11) {
                    self.pipes = v.first().copied().unwrap_or(0) as usize;
                }
                if let Ok(Some(v)) = m.tlv(0x14) {
                    self.shadow = v[1..]
                        .as_chunks::<4>()
                        .0
                        .iter()
                        .map(|c| u32::from_le_bytes(*c))
                        .collect();
                }
            }
            q::msg::WLAN_MODE => {
                if let Ok(Some(v)) = m.tlv(0x01)
                    && v == q::mode::NORMAL.to_le_bytes()
                    && ok
                {
                    self.mode_at = Some(Instant::ZERO);
                }
            }
            _ => {}
        }
        Self::send_qmi(dl, q::QMI_RESPONSE, m.hdr.txn, m.hdr.msg, ok);
    }

    fn poll(&mut self, now: Instant, dl: &mut Downlink) -> Option<Instant> {
        match self.mode_at {
            Some(t) if t == Instant::ZERO => {
                // Stamp the request with the first tick after it.
                self.mode_at = Some(now);
                Some(now + self.ready_after)
            }
            Some(t) if !self.ready && now >= t + self.ready_after => {
                self.ready = true;
                Self::send_qmi(dl, q::QMI_INDICATION, 0, q::msg::FW_READY_IND, true);
                None
            }
            Some(t) if !self.ready => Some(t + self.ready_after),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------
// Copy Engine hardware.
// ---------------------------------------------------------------------

/// One SRNG as the device sees it.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct Srng {
    base: u64,
    /// Ring size in dwords.
    size: u32,
    entry: u32,
    /// The host's pointer-word address (`TP_ADDR`/`HP_ADDR`).
    ptr_addr: u64,
    enabled: bool,
    /// Host-moved pointer (source rings: hp; destination rings: tp).
    host: u32,
    /// Device-moved pointer.
    dev: u32,
    max_len: u32,
}

impl Srng {
    fn next(&self, p: u32) -> u32 {
        (p + self.entry) % self.size.max(1)
    }
    fn slot(&self, p: u32) -> BusAddr {
        BusAddr(self.base + u64::from(p) * 4)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct CePipe {
    src: Srng,
    dst: Srng,
    status: Srng,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Ring {
    Src,
    Dst,
    Status,
}

// ---------------------------------------------------------------------
// The HTC/WMI target.
// ---------------------------------------------------------------------

/// The firmware's HTC/WMI side.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Target {
    ready_sent: bool,
    /// Connected endpoints: `(eid, service)`.
    pub endpoints: Vec<(u8, u16)>,
    /// `SETUP_COMPLETE_EX` arrived.
    pub started: bool,
    /// WMI commands seen, by id.
    pub wmi_cmds: Vec<u32>,
    /// HTT frames echoed.
    pub htt_echoed: usize,
    /// Refuse connects of this service.
    pub refuse: Option<u16>,
    /// Never send `READY`.
    pub mute: bool,
}

/// Faults only the device can express.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// The firmware crashes: MHI SYS_ERR (into RDDM when configured), the
    /// Copy Engines stop.
    Crash,
    /// The next status descriptor reports length zero.
    ZeroLength,
    /// The next pointer word written is out of range.
    BadPointer,
    /// HTC `READY` is never sent.
    NoHtcReady,
    /// Refuse HTC connects of this service.
    RefuseService(u16),
    /// Refuse QMI requests with this id.
    RefuseQmi(u16),
}

/// The device.
#[derive(Debug)]
pub struct Ath11kModel {
    cfg: ModelConfig,
    chip: &'static Chip,
    presence: Presence,
    window: u32,
    bar: BTreeMap<usize, u32>,
    soc: BTreeMap<u32, u32>,
    shadow: [u32; 36],
    mhi: MhiEngine<Wlfw>,
    ces: Vec<CePipe>,
    /// Messages waiting for a receive buffer: `(pipe, bytes, meta)`.
    pending: VecDeque<(u8, Vec<u8>, u16)>,
    target: Target,
    crashed: bool,
    zero_len: bool,
    bad_ptr: bool,
    /// Global resets seen.
    pub global_resets: u32,
}

impl Ath11kModel {
    /// A powered-on device in PBL.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let chip = cfg.chip();
        let fw = Wlfw {
            instance: chip.qmi_service_ins_id,
            ready_after: cfg.fw_ready_latency,
            ..Wlfw::default()
        };
        Self {
            mhi: MhiEngine::new(cfg.mhi.clone(), fw),
            chip,
            presence: Presence::new(regs::BAR_LEN),
            window: 0,
            bar: BTreeMap::new(),
            soc: BTreeMap::new(),
            shadow: [0; 36],
            ces: vec![CePipe::default(); chip.ce_count()],
            pending: VecDeque::new(),
            target: Target::default(),
            crashed: false,
            zero_len: false,
            bad_ptr: false,
            global_resets: 0,
            cfg,
        }
    }

    /// The configuration.
    pub fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// The MHI engine.
    pub fn mhi(&self) -> &MhiEngine<Wlfw> {
        &self.mhi
    }
    /// The WLFW firmware.
    pub fn wlfw(&self) -> &Wlfw {
        self.mhi.firmware()
    }
    /// The HTC/WMI target.
    pub fn target(&self) -> &Target {
        &self.target
    }
    /// The window register.
    pub const fn window(&self) -> u32 {
        self.window
    }
    /// The SoC register file.
    pub fn soc(&self, addr: u32) -> u32 {
        self.soc.get(&addr).copied().unwrap_or(0)
    }

    /// Inject a fault.
    pub fn inject(&mut self, cx: &mut Ctx, f: Fault) {
        match f {
            Fault::Crash => {
                self.crashed = true;
                self.mhi.inject(cx, mhi_model::Fault::SysErr);
            }
            Fault::ZeroLength => self.zero_len = true,
            Fault::BadPointer => self.bad_ptr = true,
            Fault::NoHtcReady => self.target.mute = true,
            Fault::RefuseService(s) => self.target.refuse = Some(s),
            Fault::RefuseQmi(m) => self.mhi.firmware_mut().refuse = Some(m),
        }
    }

    /// The device leaves the bus: every read is all ones.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.mhi.vanish();
    }

    /// Queue a message from the target on pipe `pipe`.
    pub fn send_to_host(&mut self, cx: &mut Ctx, pipe: u8, bytes: Vec<u8>, meta: u16) {
        self.pending.push_back((pipe, bytes, meta));
        self.deliver(cx);
    }

    // --- addressing ---------------------------------------------------

    fn soc_of(&self, bar: usize) -> Option<u32> {
        let off = bar as u32 & WINDOW_RANGE_MASK;
        let page = match bar as u32 / WINDOW_START {
            1 => self.window & 0x3f,
            2 => (self.window >> 6) & 0x3f,
            3 => (self.window >> 12) & 0x3f,
            _ => return None,
        };
        Some(page << 19 | off)
    }

    /// Which CE ring register an SoC address is: `(pipe, ring, group-2?, offset)`.
    fn ce_reg(&self, a: u32) -> Option<(usize, Ring, bool, u32)> {
        let r = self.chip.regs;
        let stride = r.ce_stride();
        for (block, is_dst) in [(r.ce0_src, false), (r.ce0_dst, true)] {
            if a < block {
                continue;
            }
            let rel = a - block;
            let pipe = (rel / stride) as usize;
            let off = rel % stride;
            if pipe >= self.ces.len() || off >= 0x1000 {
                continue;
            }
            return Some(match (is_dst, off) {
                (false, o) if o >= 0x400 => (pipe, Ring::Src, true, o - 0x400),
                (false, o) => (pipe, Ring::Src, false, o),
                (true, o) if o >= 0x408 => (pipe, Ring::Status, true, o - 0x408),
                (true, o) if o >= 0x400 => (pipe, Ring::Dst, true, o - 0x400),
                (true, o) if (0x58..0xb0).contains(&o) => (pipe, Ring::Status, false, o - 0x58),
                (true, o) => (pipe, Ring::Dst, false, o),
            });
        }
        None
    }

    fn ring(&mut self, pipe: usize, r: Ring) -> &mut Srng {
        let p = &mut self.ces[pipe];
        match r {
            Ring::Src => &mut p.src,
            Ring::Dst => &mut p.dst,
            Ring::Status => &mut p.status,
        }
    }

    fn soc_read(&mut self, a: u32) -> u32 {
        if let Some((pipe, r, g2, off)) = self.ce_reg(a) {
            let s = *self.ring(pipe, r);
            return match (g2, off) {
                (true, 0) => {
                    if r == Ring::Status {
                        s.dev
                    } else {
                        s.host
                    }
                }
                (true, 4) => {
                    if r == Ring::Status {
                        s.host
                    } else {
                        s.dev
                    }
                }
                _ => self.soc(a),
            };
        }
        match a {
            soc::TCSR_SOC_HW_SUB_VER => self.cfg.sub_version,
            _ => self.soc(a),
        }
    }

    fn soc_write(&mut self, cx: &mut Ctx, a: u32, v: u32) {
        if let Some((pipe, r, g2, off)) = self.ce_reg(a) {
            self.ce_write(cx, pipe, r, g2, off, v);
            return;
        }
        self.soc.insert(a, v);
    }

    fn ce_write(&mut self, cx: &mut Ctx, pipe: usize, r: Ring, g2: bool, off: u32, v: u32) {
        let s = self.ring(pipe, r);
        if g2 {
            match (r, off) {
                (Ring::Status, 4) | (Ring::Src | Ring::Dst, 0) => s.host = v,
                _ => s.dev = v,
            }
            match r {
                Ring::Src => self.consume(cx, pipe),
                Ring::Dst | Ring::Status => self.deliver(cx),
            }
            return;
        }
        let producer = r != Ring::Status;
        match off {
            0x00 => s.base = (s.base & !0xffff_ffff) | u64::from(v),
            0x04 => {
                s.base = (s.base & 0xffff_ffff) | u64::from(v & 0xff) << 32;
                s.size = (v >> 8) & 0xf_ffff;
            }
            0x08 => s.entry = v & 0xff,
            0x10 => s.enabled = v & regs::srng::misc::SRNG_ENABLE != 0,
            0x1c if producer => s.ptr_addr = (s.ptr_addr & !0xffff_ffff) | u64::from(v),
            0x20 if producer => s.ptr_addr = (s.ptr_addr & 0xffff_ffff) | u64::from(v) << 32,
            0x14 if !producer => s.ptr_addr = (s.ptr_addr & !0xffff_ffff) | u64::from(v),
            0x18 if !producer => s.ptr_addr = (s.ptr_addr & 0xffff_ffff) | u64::from(v) << 32,
            0xb0 if r == Ring::Dst => s.max_len = v & 0xffff,
            _ => {}
        }
    }

    fn write_ptr(&mut self, cx: &mut Ctx, pipe: usize, r: Ring) {
        let bad = std::mem::take(&mut self.bad_ptr);
        let s = *self.ring(pipe, r);
        let v = if bad { s.size + 1 } else { s.dev };
        cx.write_u32_le(BusAddr(s.ptr_addr), v);
    }

    /// Consume host → target descriptors on `pipe`.
    fn consume(&mut self, cx: &mut Ctx, pipe: usize) {
        if self.crashed {
            return;
        }
        loop {
            let s = self.ces[pipe].src;
            if !s.enabled || s.size == 0 || s.dev == s.host {
                return;
            }
            let mut raw = [0u8; 16];
            cx.read(s.slot(s.dev), &mut raw);
            let d = SrcDesc::decode(&raw);
            let mut bytes = vec![0u8; d.len as usize];
            cx.read(BusAddr(d.addr), &mut bytes);
            self.ces[pipe].src.dev = s.next(s.dev);
            self.write_ptr(cx, pipe, Ring::Src);
            self.on_frame(cx, pipe as u8, &bytes);
        }
    }

    /// Put waiting messages into posted receive buffers.
    fn deliver(&mut self, cx: &mut Ctx) {
        let mut keep = VecDeque::new();
        while let Some((pipe, bytes, meta)) = self.pending.pop_front() {
            let p = pipe as usize;
            let Some(c) = self.ces.get(p).copied() else {
                continue;
            };
            let (d, st) = (c.dst, c.status);
            let posted = d.enabled && st.enabled && d.size != 0 && d.dev != d.host;
            if !posted || self.crashed {
                keep.push_back((pipe, bytes, meta));
                continue;
            }
            let mut raw = [0u8; 8];
            cx.read(d.slot(d.dev), &mut raw);
            let buf = DstDesc::decode(&raw);
            let len = bytes.len().min(d.max_len.max(1) as usize);
            cx.write(BusAddr(buf.addr), &bytes[..len]);
            let len = if std::mem::take(&mut self.zero_len) {
                0
            } else {
                len as u16
            };
            let sd = StatusDesc {
                len,
                meta,
                ring_id: 80 + pipe,
                loop_cnt: 1,
                byte_swap: false,
            };
            cx.write(st.slot(st.dev), &sd.encode());
            self.ces[p].dst.dev = d.next(d.dev);
            self.ces[p].status.dev = st.next(st.dev);
            self.write_ptr(cx, p, Ring::Dst);
            self.write_ptr(cx, p, Ring::Status);
        }
        self.pending = keep;
    }

    // --- the HTC/WMI target ---------------------------------------------

    fn dl_pipe(&self, service: u16) -> u8 {
        self.chip.service_pipes(service).map_or(1, |(_, dl)| dl)
    }

    fn htc_send(
        &mut self,
        cx: &mut Ctx,
        eid: u8,
        service: u16,
        payload: &[u8],
        credit: Option<u8>,
    ) {
        let trailer: Vec<u8> = credit.map_or(Vec::new(), |e| {
            vec![htc::RECORD_CREDITS, 4, 0, 0, e, 1, 0, 0]
        });
        let h = Header {
            eid,
            flags: if trailer.is_empty() {
                0
            } else {
                htc::FLAG_TRAILER_PRESENT
            },
            payload_len: (payload.len() + trailer.len()) as u16,
            ctrl0: trailer.len() as u8,
            ctrl1: 0,
        };
        let mut f = h.encode().to_vec();
        f.extend_from_slice(payload);
        f.extend_from_slice(&trailer);
        let pipe = self.dl_pipe(service);
        self.send_to_host(cx, pipe, f, u16::from(eid));
    }

    fn maybe_ready(&mut self, cx: &mut Ctx) {
        if self.target.ready_sent || self.target.mute || self.crashed || !self.mhi.firmware().ready
        {
            return;
        }
        self.target.ready_sent = true;
        let r = Ready {
            credit_count: self.cfg.credits,
            credit_size: self.cfg.credit_size,
            max_endpoints: 8,
        };
        self.htc_send(cx, 0, svc::RSVD_CTRL, &r.encode(), None);
    }

    fn service_of(&self, eid: u8) -> Option<u16> {
        self.target
            .endpoints
            .iter()
            .find(|e| e.0 == eid)
            .map(|e| e.1)
    }

    fn on_frame(&mut self, cx: &mut Ctx, _pipe: u8, frame: &[u8]) {
        let Ok(f) = Frame::parse(frame) else { return };
        let p = &frame[f.payload.0..f.payload.1];
        let eid = f.hdr.eid;
        if eid == 0 {
            if let Ok(c) = ConnectService::decode(p) {
                let refused = self.target.refuse == Some(c.service)
                    || self.chip.service_pipes(c.service).is_none();
                let new = self.target.endpoints.len() as u8 + 1;
                let resp = ConnectResponse {
                    service: c.service,
                    status: if refused {
                        htc::status::NOT_FOUND
                    } else {
                        htc::status::SUCCESS
                    },
                    eid: new,
                    max_msg_size: 2048,
                };
                if !refused {
                    self.target.endpoints.push((new, c.service));
                }
                self.htc_send(cx, 0, svc::RSVD_CTRL, &resp.encode(), None);
            } else if htc::message_id(p) == Ok(htc::msg::SETUP_COMPLETE_EX) {
                self.target.started = true;
                if let Some(&(e, s)) = self
                    .target
                    .endpoints
                    .iter()
                    .find(|e| e.1 == svc::WMI_CONTROL)
                {
                    let mut out = [0u8; 256];
                    let body = [0u8; wmi::SERVICE_READY_EVENT_LEN];
                    let n = wmi::build(
                        &mut out,
                        wmi::id::SERVICE_READY_EVENT,
                        &[(wmi::tag::SERVICE_READY_EVENT, &body)],
                    )
                    .unwrap();
                    self.htc_send(cx, e, s, &out[..n], None);
                }
            }
            return;
        }
        let Some(service) = self.service_of(eid) else {
            return;
        };
        let credit = if self.chip.credit_flow && svc::is_wmi_control(service) {
            Some(eid)
        } else {
            None
        };
        match service {
            s if svc::is_wmi_control(s) => {
                let Ok((id, body)) = wmi::split(p) else {
                    return;
                };
                self.target.wmi_cmds.push(id);
                let mut out = [0u8; 2048];
                let n = if id == wmi::id::INIT_CMD {
                    let r = ReadyEvent {
                        abi_version: 1,
                        mac_addr: self.cfg.mac,
                        status: 0,
                        num_total_peers: 33,
                        num_extra_peers: 0,
                    };
                    wmi::build(
                        &mut out,
                        wmi::id::READY_EVENT,
                        &[(wmi::tag::READY_EVENT, &r.encode())],
                    )
                    .unwrap()
                } else {
                    out[..4].copy_from_slice(&wmi::cmd_header(id));
                    out[4..4 + body.len()].copy_from_slice(body);
                    4 + body.len()
                };
                self.htc_send(cx, eid, s, &out[..n], credit);
            }
            svc::HTT_DATA_MSG => {
                self.target.htt_echoed += 1;
                self.htc_send(cx, eid, service, p, None);
            }
            _ => {}
        }
    }

    // --- BAR access -----------------------------------------------------

    fn read32(&mut self, cx: &mut Ctx, offset: usize) -> u32 {
        if self.mhi.serves(offset) {
            return self.mhi.mmio_read(cx, offset, Width::W32) as u32;
        }
        let shadow = self.chip.regs.shadow_base as usize;
        if shadow != 0 && (shadow..shadow + 36 * 4).contains(&offset) {
            return self.shadow[(offset - shadow) / 4];
        }
        match offset {
            o if o == regs::TCSR_SOC_HW_VERSION.offset => self.cfg.soc_version,
            o if o == self.chip.window_reg => self.window | regs::WINDOW_ENABLE_BIT,
            o if o < WINDOW_START as usize => self.bar.get(&o).copied().unwrap_or(0),
            o => match self.soc_of(o) {
                Some(a) => self.soc_read(a),
                None => 0,
            },
        }
    }

    fn write32(&mut self, cx: &mut Ctx, offset: usize, v: u32) {
        if self.mhi.serves(offset) {
            self.mhi.mmio_write(cx, offset, Width::W32, u64::from(v));
            return;
        }
        let shadow = self.chip.regs.shadow_base as usize;
        if shadow != 0 && (shadow..shadow + 36 * 4).contains(&offset) {
            let i = (offset - shadow) / 4;
            self.shadow[i] = v;
            if let Some(&target) = self.mhi.firmware().shadow.get(i)
                && let Some((pipe, r, true, off)) = self.ce_reg(target)
            {
                self.ce_write(cx, pipe, r, true, off, v);
            }
            return;
        }
        match offset {
            o if o == self.chip.window_reg => self.window = v & !regs::WINDOW_ENABLE_BIT,
            o if o == regs::PCIE_SOC_GLOBAL_RESET.offset => {
                let was = self.bar.get(&o).copied().unwrap_or(0);
                if was & 1 != 0 && v & 1 == 0 {
                    // Out of global reset: the window register is cleared.
                    self.window = 0;
                    self.global_resets += 1;
                    // The SoC restarts: the Copy Engines and the target forget.
                    self.ces = vec![CePipe::default(); self.chip.ce_count()];
                    self.pending.clear();
                    self.target = Target {
                        refuse: self.target.refuse,
                        mute: self.target.mute,
                        ..Target::default()
                    };
                    self.crashed = false;
                }
                self.bar.insert(o, v);
            }
            o if o < WINDOW_START as usize => {
                self.bar.insert(o, v);
            }
            o => {
                if let Some(a) = self.soc_of(o) {
                    self.soc_write(cx, a, v);
                }
            }
        }
    }
}

impl Device for Ath11kModel {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        match width {
            Width::W32 => u64::from(self.read32(cx, offset)),
            Width::W64 => {
                u64::from(self.read32(cx, offset)) | u64::from(self.read32(cx, offset + 4)) << 32
            }
            _ => {
                let w = self.read32(cx, offset & !3);
                u64::from(w >> ((offset & 3) * 8)) & width.mask()
            }
        }
    }

    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        match width {
            Width::W64 => {
                self.write32(cx, offset, value as u32);
                self.write32(cx, offset + 4, (value >> 32) as u32);
            }
            _ => self.write32(cx, offset, value as u32),
        }
    }

    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let next = self.mhi.tick(cx);
        self.maybe_ready(cx);
        self.deliver(cx);
        next
    }

    fn irq_asserted(&self) -> bool {
        !self.mhi.asserted_vectors().is_empty()
    }

    fn asserted_vectors(&self) -> Vec<u16> {
        self.mhi.asserted_vectors()
    }
}

/// The SBL and AMSS bytes a model expects for an image of `len` bytes
/// built by [`image`]: the first `sbl_size` bytes go over BHI, the rest
/// over BHIe (`mhi_fw_load_handler()` with `fbc_download`).
#[must_use]
pub fn image(len: usize) -> Vec<u8> {
    (0..len).map(|i| (i * 7 + i / 251) as u8).collect()
}

/// A model configuration that checks the image `fw` is delivered (the
/// first `sbl_size` bytes by BHI, the whole image by BHIe, as ath11k's
/// `fbc_download` does).
#[must_use]
pub fn with_image(mut cfg: ModelConfig, fw: &[u8], sbl_size: usize) -> ModelConfig {
    cfg.mhi.sbl = Some(fw[..sbl_size.min(fw.len())].to_vec());
    cfg.mhi.amss = Some(fw.to_vec());
    cfg
}

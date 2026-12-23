//! Independent WCN3990 target. The model walks the programmed 64-bit
//! CE rings, executes gathers, writes the DDR index table, latches W1C
//! interrupts and exchanges HTC control and data messages.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use ath10k::{Engine, ce::Descriptor, regs as r, target::HOST};
use core::time::Duration;
use hw::{BusAddr, ByteSource, Instant, Reg, time::us};
use qca_fw::htc::{self, ConnectResponse, ConnectService, Header, Ready, msg, svc};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};

mod htt;
mod wdi;
pub use wdi::Accelerator;
mod wmi;
pub use htt::{DataPlane, Delivery, Reception, Transmitted};
pub use wmi::{Discovery, Filters, Interface, Path, Radio, Roaming, Service};

/// Below are the shadow registers, which never sleep.
const ENGINES: usize = 0x24_0000;

/// Target advertisements.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Time from first posting a control response buffer until READY.
    pub startup: Duration,
    /// Advertised HTC credit byte size.
    pub credit_size: u16,
    /// Advertised total credits, before the WCN3990 workaround.
    pub credits: u16,
    /// Loop WMI and HTT payloads back for transport-only scenarios.
    pub loopback: bool,
    /// Run the WMI firmware personality, overriding loopback.
    pub wmi: bool,
    /// Advertise host-managed roaming and neighbor report extensions.
    pub roaming: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            startup: us(21),
            credit_size: 2048,
            credits: 8,
            loopback: true,
            wmi: false,
            roaming: false,
        }
    }
}

impl ModelConfig {
    /// Exercise management and the 64-bit HTT data path together.
    #[must_use]
    pub fn firmware() -> Self {
        Self {
            loopback: false,
            wmi: true,
            ..Self::default()
        }
    }
}

/// Persistent transport fault. Set [`Self::None`] to remove it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Fault {
    /// Normal operation.
    #[default]
    None,
    /// Withhold READY.
    Silent,
    /// Drop a connect reply.
    Lost,
    /// Reject the specified service.
    Reject(u16),
    /// Respond with an endpoint outside the allowed range.
    Endpoint,
    /// Ignore host interrupt mask writes on one copy engine.
    Mask(Engine),
    /// Stop consuming source descriptors.
    Pause,
    /// Oversized RX descriptor length.
    Length,
    /// Withhold the WMI credit.
    NoCredit,
    /// Corrupt a reported CE read pointer.
    Index,
    /// Return a different HTT major version.
    Version(u8),
    /// Suppress the HTT version response.
    NoVersion,
    /// Leave transmitted packets owned by firmware.
    NoTxStatus,
    /// Complete an ID outside the configured bank.
    TxStatus,
    /// Omit the RX ownership flag.
    NoDone,
    /// Corrupt an indicated DMA address.
    RxAddress,
    /// Suppress a WMI event by identifier.
    DropEvent(u32),
    /// Advertise an incompatible WMI namespace.
    BadAbi,
    /// Advertise only 32-bit address chunks.
    Narrow,
    /// Withhold the ICNSS2 uniform HTT length service.
    LegacyHttLength,
    /// Withhold NAN discovery and data services at startup.
    NoNan,
    /// Withhold NAN data service only.
    NoNanData,
    /// Report host-managed receive reordering.
    HostReorder,
    /// Reject WMI INIT.
    InitStatus(u32),
    /// Reject a start, key or association command.
    Status(u32),
    /// Reject entry to WOW with this HTC reason code.
    SuspendRejected(u8),
    /// Withhold HTC SEND_SUSPEND_COMPLETE.
    NoSuspend,
    /// Withhold a management TX status.
    NoMgmt,
    /// Defer one particular accelerator opcode until release.
    WdiHold(u16),
    /// Override the advertised HTT minor version.
    Minor(u8),
    /// Supply a particular firmware wake reason.
    WakeReason(u32),
}

/// One delivered source transaction, after hardware gather.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Transfer {
    /// Uplink engine.
    pub engine: Engine,
    /// CE metadata.
    pub metadata: u16,
    /// Number of descriptors in this gather.
    pub fragments: u16,
    /// Entire frame including HTC header.
    pub frame: Vec<u8>,
}

/// Device state. Invoke [`Model::new`] with an independent
/// [`sim::Sim`] DMA bus.
pub struct Model {
    cfg: ModelConfig,
    fault: Fault,
    presence: Presence,
    regs: BTreeMap<usize, u32>,
    queues: [VecDeque<Vec<u8>>; HOST],
    transfers: Vec<Transfer>,
    violations: Vec<&'static str>,
    ready: Option<Instant>,
    ready_sent: bool,
    rests: bool,
    shadow_rx: u16,
    connected: BTreeMap<u16, u8>,
    setup: bool,
    data: DataPlane,
    wdi: Option<Accelerator>,
    radio: Radio,
}
impl Model {
    /// New device with reset copy engines.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            fault: Fault::None,
            presence: Presence::new(r::CE_RRI_HIGH.offset + 4),
            regs: BTreeMap::new(),
            queues: std::array::from_fn(|_| VecDeque::new()),
            transfers: vec![],
            violations: vec![],
            ready: None,
            ready_sent: false,
            rests: false,
            shadow_rx: 0,
            connected: BTreeMap::new(),
            setup: false,
            data: DataPlane::default(),
            wdi: None,
            radio: Radio::default(),
        }
    }
    /// Immutable advertisement.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Set a persistent fault.
    pub const fn inject(&mut self, fault: Fault) {
        self.fault = fault;
    }
    /// From now on it sleeps while no interrupt is pending. Whoever
    /// touches its engines then has crashed the machine.
    pub const fn rest(&mut self) {
        self.rests = true;
    }
    fn touched(&mut self, off: usize) {
        if self.rests && off >= ENGINES && self.pending() == 0 {
            self.violations.push("touched while asleep");
        }
    }
    /// Surprise removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Reset the target and all engine state, retaining the configuration.
    pub fn reset(&mut self) {
        *self = Self::new(self.cfg);
    }
    /// All uplink traffic.
    pub fn transfers(&self) -> &[Transfer] {
        &self.transfers
    }
    /// Protocol or register violations by the host.
    pub fn violations(&self) -> &[&'static str] {
        &self.violations
    }
    /// Whether SETUP_COMPLETE_EX was accepted.
    pub const fn started(&self) -> bool {
        self.setup
    }
    /// Receive engines whose tail was published via a shadow register.
    pub const fn shadow_rx(&self) -> u16 {
        self.shadow_rx
    }
    /// Accepted endpoint.
    pub fn endpoint(&self, service: u16) -> Option<u8> {
        self.connected.get(&service).copied()
    }
    /// Read one register.
    pub fn reg(&self, off: usize) -> u32 {
        if off == r::CE_WRAP_INTR_SUM.offset {
            return u32::from(self.pending()) << 12;
        }
        self.regs.get(&off).copied().unwrap_or(0)
    }
    /// Seed a register or simulate a stale index.
    pub fn set(&mut self, reg: usize, v: u32) {
        self.regs.insert(reg, v);
    }
    fn read_reg<T>(&self, id: Engine, reg: Reg<T>) -> u32 {
        self.reg(reg.at(id as usize, r::STRIDE).offset)
    }
    fn write_reg<T>(&mut self, id: Engine, reg: Reg<T>, v: u32) {
        self.set(reg.at(id as usize, r::STRIDE).offset, v);
    }
    fn pending(&self) -> u16 {
        if !self.presence.is_present() {
            return 0;
        }
        (0..ath10k::target::COUNT)
            .filter(|&i| {
                let word = |off| self.reg(off + i * r::STRIDE);
                word(r::HOST_IS.offset) & word(r::HOST_IE.offset) != 0
                    || word(r::MISC_IS.offset) & word(r::MISC_IE.offset) != 0
            })
            .fold(0, |mask, i| mask | 1 << i)
    }
    /// Raise CE status bits independently of a DMA completion.
    pub fn raise(&mut self, id: Engine, host: u32, misc: u32) {
        if !self.presence.is_present() {
            return;
        }
        self.write_reg(id, r::HOST_IS, self.read_reg(id, r::HOST_IS) | host);
        self.write_reg(id, r::MISC_IS, self.read_reg(id, r::MISC_IS) | misc);
    }

    /// Deliver raw HTC bytes to a specific CE including a possibly
    /// malformed header, or enqueue them until space is posted.
    pub fn deliver(&mut self, cx: &mut Ctx, id: Engine, data: &[u8]) {
        if !self.presence.is_present() {
            return;
        }
        self.queues[id.index()].push_back(data.to_vec());
        self.produce(cx, id);
    }
    /// Emit a framed event with an optional WMI credit report.
    pub fn message(
        &mut self,
        cx: &mut Ctx,
        id: Engine,
        eid: u8,
        payload: &[u8],
        credit: Option<u8>,
    ) {
        let trailer = if credit.is_some() { 8 } else { 0 };
        let h = Header {
            eid,
            payload_len: (payload.len() + trailer) as u16,
            ctrl0: trailer as u8,
            flags: if trailer > 0 { 2 } else { 0 },
            ctrl1: 0,
        };
        let mut bytes = h.encode().to_vec();
        bytes.extend_from_slice(payload);
        if let Some(endpoint) = credit {
            bytes.extend_from_slice(&[1, 4, 0, 0, endpoint, 1, 0, 0]);
        }
        self.deliver(cx, id, &bytes);
    }
    fn control(&mut self, cx: &mut Ctx, b: &[u8]) {
        match htc::message_id(b) {
            Ok(msg::CONNECT_SERVICE) => {
                let Ok(req) = ConnectService::decode(b) else {
                    self.violations.push("short connect request");
                    return;
                };
                if self.fault == Fault::Lost {
                    return;
                }
                let expect = if req.service == svc::WMI_CONTROL {
                    0x100
                } else {
                    8
                };
                if req.flags != expect || self.connected.contains_key(&req.service) {
                    self.violations
                        .push("incorrect endpoint credit policy or duplicate service");
                }
                let mut eid = self.connected.len() as u8 + 1;
                if self.fault == Fault::Endpoint {
                    eid = 0xfe;
                }
                let status = u8::from(self.fault == Fault::Reject(req.service));
                if status == 0 {
                    self.connected.insert(req.service, eid);
                }
                let response = ConnectResponse {
                    service: req.service,
                    status,
                    eid,
                    max_msg_size: 2040,
                };
                self.message(cx, Engine::Event, 0, &response.encode(), None);
            }
            Ok(msg::SETUP_COMPLETE_EX) => {
                if b.len() != 12
                    || b[2..].iter().any(|&x| x != 0)
                    || self.endpoint(svc::WMI_CONTROL).is_none()
                    || self.endpoint(svc::HTT_DATA_MSG).is_none()
                    || self.endpoint(0x301).is_some() != self.endpoint(0x302).is_some()
                {
                    self.violations.push("invalid HTC setup");
                } else {
                    self.setup = true;
                    if self.cfg.wmi {
                        self.advertise(cx);
                    }
                }
            }
            _ => self.violations.push("unknown HTC control"),
        }
    }
    fn process(&mut self, cx: &mut Ctx, tx: Transfer) {
        let Ok(h) = Header::decode(&tx.frame) else {
            self.violations.push("short transfer");
            return;
        };
        let body = &tx.frame[8..];
        let legacy = tx.engine == Engine::Transmit
            && body.first() == Some(&1)
            && self.endpoint(0x301).is_some()
            && self
                .radio
                .resources
                .get(43)
                .is_none_or(|f| f & (1 << 19) == 0);
        let expected = if legacy { tx.frame.len() } else { body.len() };
        if usize::from(h.payload_len) != expected {
            self.violations.push("HTC length differs from CE gather");
            return;
        }
        match tx.engine {
            Engine::Control if h.eid == 0 => self.control(cx, body),
            Engine::Command if self.setup && Some(h.eid) == self.endpoint(svc::WMI_CONTROL) => {
                if h.flags != 1 {
                    self.violations.push("missing WMI credit request");
                }
                let credit = (self.fault != Fault::NoCredit).then_some(h.eid);
                if self.cfg.wmi {
                    self.command(cx, body, credit);
                } else if self.cfg.loopback {
                    self.message(cx, Engine::Event, h.eid, body, credit);
                } else if credit.is_some() {
                    self.message(cx, Engine::Event, h.eid, &[], credit);
                }
            }
            Engine::Transmit if self.setup && Some(h.eid) == self.endpoint(svc::HTT_DATA_MSG) => {
                if h.flags != 0 {
                    self.violations.push("HTT credit request");
                }
                if self.cfg.wmi && !self.radio.live {
                    self.violations.push("HTT setup before WMI ready");
                } else if self.cfg.loopback && !self.cfg.wmi {
                    self.message(cx, Engine::Data, h.eid, body, None);
                } else {
                    self.htt_command(cx, h.eid, body, tx.fragments);
                }
            }
            _ => self.violations.push("unnegotiated or misrouted service"),
        }
        self.transfers.push(tx);
    }

    fn base(&self, id: Engine) -> BusAddr {
        let (lo, hi) = if id.source() {
            (r::SR_BASE_ADDR_LO, r::SR_BASE_ADDR_HI)
        } else {
            (r::DR_BASE_ADDR_LO, r::DR_BASE_ADDR_HI)
        };
        BusAddr(u64::from(self.read_reg(id, lo)) | (u64::from(self.read_reg(id, hi) & 0x1f) << 32))
    }

    fn complete(&mut self, cx: &mut Ctx, id: Engine, next: u32) {
        let read = if id.source() {
            r::CURRENT_SRRI
        } else {
            r::CURRENT_DRRI
        };
        let next = if self.fault == Fault::Index && id.source() {
            0xa55a
        } else {
            next
        };
        self.write_reg(id, read, next);
        if self.read_reg(id, r::CTRL1) & (1 << 19) != 0 {
            let bus = BusAddr(
                u64::from(self.reg(r::CE_RRI_LOW.offset))
                    | (u64::from(self.reg(r::CE_RRI_HIGH.offset)) << 32),
            );
            let off = bus.offset(id as u64 * 4);
            let old = cx.read_u32_le(off);
            let word = if id.source() {
                old & 0xffff_0000 | next
            } else {
                old & 0xffff | next << 16
            };
            cx.write_u32_le(off, word);
        } else {
            self.violations.push("RRI disabled");
        }
        self.raise(id, 1, 0);
    }

    fn consume(&mut self, cx: &mut Ctx, id: Engine) {
        if !self.presence.is_present() || !id.source() || self.fault == Fault::Pause {
            return;
        }
        let depth = self.read_reg(id, r::SR_SIZE);
        if depth == 0 {
            return;
        }
        let mut head = self.read_reg(id, r::CURRENT_SRRI);
        let tail = self.read_reg(id, r::SR_WR_INDEX);
        if head >= depth || tail >= depth || !depth.is_power_of_two() {
            self.violations.push("invalid source indices");
            return;
        }
        let max = self.read_reg(id, r::CTRL1) & 0xffff;
        let mut frame = Vec::new();
        let mut fragments = 0;
        let mut attributes = 0;
        let separate = self.endpoint(0x301).is_some();
        while head != tail {
            let mut bytes = [0u8; 16];
            cx.read(self.base(id).offset(u64::from(head) * 16), &mut bytes);
            let mut d = Descriptor::decode(&bytes, 0).unwrap();
            if separate {
                d.metadata = bytes.u16_at(10);
                d.gather = bytes[7] & 0x80 != 0;
            }
            let n = usize::from(d.bytes);
            if n == 0 || frame.len() + n > max as usize {
                self.violations.push("invalid source transfer size");
                return;
            }
            if (bytes.u32_at(4) >> 31 != 0) != d.gather {
                self.violations.push("gather bit mismatch");
            }
            let start = frame.len();
            frame.resize(start + n, 0);
            cx.read(d.addr, &mut frame[start..]);
            if separate {
                if d.metadata != u16::from(frame[0]) {
                    self.violations.push("incorrect ICNSS2 CE transfer ID");
                }
                let attr = bytes.u32_at(4) & 0x7fff_ffe0;
                if fragments == 0 {
                    attributes = attr & 0xe0;
                    let offset = if attributes != 0 { 28 << 16 } else { 0 };
                    if attr != attributes | offset || attributes != 0 && !d.gather {
                        self.violations.push("bad CE packet offset");
                    }
                } else if attr != attributes {
                    self.violations
                        .push("inconsistent CE classification attributes");
                }
            }
            fragments += 1;
            head = (head + 1) & (depth - 1);
            if !d.gather {
                if separate && fragments > 1 && frame.len() >= 28 {
                    let mode = frame[9] >> 5;
                    let classified = frame[9] & 16 != 0;
                    let expected = match mode {
                        4 => 2,
                        2 if attributes != 0 => 3,
                        _ => 0,
                    };
                    if attributes != (expected << 6) | (u32::from(classified) << 5) {
                        self.violations.push("CE and HTT packet types disagree");
                    }
                }
                self.complete(cx, id, head);
                self.process(
                    cx,
                    Transfer {
                        engine: id,
                        metadata: d.metadata,
                        fragments,
                        frame: core::mem::take(&mut frame),
                    },
                );
                fragments = 0;
            }
        }
        if fragments > 0 {
            self.violations.push("partial gather");
        }
    }

    fn produce(&mut self, cx: &mut Ctx, id: Engine) {
        if !self.presence.is_present() || id.source() {
            return;
        }
        let depth = self.read_reg(id, r::DR_SIZE);
        if depth == 0 {
            return;
        }
        let mut head = self.read_reg(id, r::CURRENT_DRRI);
        let tail = self.read_reg(id, r::DR_WR_INDEX);
        if head >= depth || tail >= depth || !depth.is_power_of_two() {
            self.violations.push("invalid destination indices");
            return;
        }
        while head != tail {
            let Some(frame) = self.queues[id.index()].pop_front() else {
                break;
            };
            let offset = self.base(id).offset(u64::from(head) * 16);
            let addr = BusAddr(cx.read_u64_le(offset));
            if cx.read_u32_le(offset.offset(8)) & 0xffff != 0 {
                self.violations.push("RX entry reused without clearing");
            }
            if frame.is_empty() || frame.len() > id.capacity() {
                self.violations.push("model frame too large");
                return;
            }
            cx.write(addr, &frame);
            let n = if self.fault == Fault::Length {
                u16::MAX
            } else {
                frame.len() as u16
            };
            cx.write(offset.offset(8), &n.to_le_bytes());
            head = (head + 1) & (depth - 1);
            self.complete(cx, id, head);
        }
    }

    /// Resume consumption after removing [`Fault::Pause`].
    pub fn service(&mut self, cx: &mut Ctx) {
        for id in Engine::TX {
            self.consume(cx, id);
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.touched(off);
        self.reg(off)
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        self.touched(off);
        for id in Engine::ALL {
            let is = |offset: usize| off == offset + id as usize * r::STRIDE;
            if is(r::HOST_IE.offset) && self.fault == Fault::Mask(id) {
                return;
            }
            if is(r::HOST_IS.offset) || is(r::MISC_IS.offset) {
                self.set(off, self.reg(off) & !v);
                return;
            }
            if off == r::SHADOW_SR_WR_INDEX.offset + 4 * id as usize {
                self.write_reg(id, r::SR_WR_INDEX, v);
                self.consume(cx, id);
                return;
            }
            let shadow = off == 0x3_2030 + 4 * id as usize;
            if shadow || is(r::DR_WR_INDEX.offset) {
                if shadow {
                    self.shadow_rx |= id.bit();
                } else if self.shadow_rx & id.bit() != 0 {
                    self.violations.push("bypassed receive shadow");
                }
                self.write_reg(id, r::DR_WR_INDEX, v);
                if id == Engine::Event && !self.ready_sent && self.ready.is_none() {
                    let when = cx.now() + self.cfg.startup;
                    self.ready = Some(when);
                    cx.wake_at(when);
                }
                self.produce(cx, id);
                return;
            }
            if is(r::SR_WR_INDEX.offset) {
                self.violations.push("shadow doorbell bypassed");
            }
        }
        self.set(off, v);
    }
}

impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, w) {
            return v;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if self.ready.is_some_and(|at| cx.now() >= at) {
            self.ready = None;
            self.ready_sent = true;
            if self.fault != Fault::Silent {
                let ready = Ready {
                    credit_count: self.cfg.credits,
                    credit_size: self.cfg.credit_size,
                    max_endpoints: 9,
                };
                self.message(cx, Engine::Event, 0, &ready.encode(), None);
            }
        }
        self.ready
    }
    fn irq_asserted(&self) -> bool {
        self.pending() != 0
    }
    fn asserted_vectors(&self) -> Vec<u16> {
        let bits = self.pending();
        (0..ath10k::target::COUNT as u16)
            .filter(|&id| bits & (1 << id) != 0)
            .collect()
    }
}

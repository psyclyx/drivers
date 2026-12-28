//! GPI context state machine, descriptor fetch, DMA, IRQ and event ring.
//! Serial traffic is routed through the shared I²C and SPI target buses.
#![forbid(unsafe_code)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
use hw::{BusAddr, Reg};
use qcom_gpi::regs::{
    CH_CMD, CH_CNTXT_0, CH_DOORBELL_0, CH_R_LENGTH, CH_RING_BASE_LSB, CH_RING_RP_LSB,
    CH_RING_WP_LSB, CH_SCRATCH_0, CNTXT_GLOB_IRQ_CLR, CNTXT_GLOB_IRQ_EN, CNTXT_GLOB_IRQ_STTS,
    CNTXT_GPII_IRQ_CLR, CNTXT_GPII_IRQ_EN, CNTXT_GPII_IRQ_STTS, CNTXT_SRC_CH_IRQ_CLR,
    CNTXT_SRC_CH_IRQ_MSK, CNTXT_SRC_EV_CH_IRQ, CNTXT_SRC_EV_CH_IRQ_CLR, CNTXT_SRC_EV_CH_IRQ_MSK,
    CNTXT_SRC_GPII_CH_IRQ, CNTXT_SRC_IEOB_IRQ, CNTXT_SRC_IEOB_IRQ_CLR, CNTXT_SRC_IEOB_IRQ_MSK,
    CNTXT_TYPE_IRQ, CNTXT_TYPE_IRQ_MSK, ERROR_LOG, ERROR_LOG_CLR, EV_CH_CMD, EV_CH_DOORBELL_0,
    EV_CNTXT_0, EV_R_LENGTH, EV_RING_BASE_LSB, EV_RING_RP_LSB, EV_RING_WP_LSB,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;
/// Asynchronous behavior.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Pending control polls before completion.
    pub command_delay: u16,
    /// Complete the TX descriptor before its linked RX.
    pub tx_first: bool,
    /// Report every byte of a TX chain in its event, not the last part.
    pub chain_total: bool,
}

/// Injected device behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore the next write to a register offset.
    Ignore(usize),
    /// Defer command interrupt until release.
    HoldCommand,
    /// Reject next command with state 15.
    RejectCommand,
    /// Consume no data in next transaction.
    Stall,
    /// Truncate one completion.
    Short,
    /// Insert a skipped event.
    Stale,
    /// Report the wrong descriptor pointer.
    WrongPointer,
    /// Report channel 2.
    InvalidChannel,
    /// Serial engine error on the next transaction.
    Status(u16),
    /// Raise a global error now.
    Global(u32),
    /// Raise a general error now.
    General(u32),
    /// Report asynchronous QUP status before transfers.
    Notify(u32),
    /// Report an unaligned event cursor.
    BadCursor,
}

#[derive(Clone, Copy, Debug)]
struct Command {
    channel: usize,
    op: u8,
    remaining: u16,
    hold: bool,
    reject: bool,
}
#[derive(Clone, Copy, Debug)]
struct Element {
    ptr: u64,
    index: u32,
    w: [u32; 4],
}
impl Element {
    fn kind(self) -> u8 {
        (self.w[3] >> 16) as u8
    }
    fn len(self) -> usize {
        match self.kind() {
            0x10 => (self.w[2] & 0xff_ffff) as usize,
            0x11 => (self.w[2] & 15) as usize,
            _ => 0,
        }
    }
    fn address(self) -> u64 {
        u64::from(self.w[0]) | u64::from(self.w[1]) << 32
    }
    fn data(self, cx: &Ctx) -> Vec<u8> {
        let mut data = vec![0; self.len()];
        if self.kind() == 0x11 {
            data.copy_from_slice(&self.address().to_le_bytes()[..self.len()]);
        } else if !data.is_empty() {
            cx.read(BusAddr(self.address()), &mut data);
        }
        data
    }
}
/// GPI execution environment.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: Box<[u32]>,
    state: [u8; 3],
    command: Option<Command>,
    fault: Option<Injection>,
    ignored: Option<usize>,
    locked: bool,
    /// Wire-level SPI targets.
    pub spi: spi_model::TargetBus,
    /// Wire-level I²C targets.
    pub i2c: i2c_model::TargetBus,
    /// Bytes fed into the UART RX side.
    pub uart_in: VecDeque<u8>,
    /// Bytes emitted by the UART TX side.
    pub uart_out: Vec<u8>,
    /// Commands observed by the control processor, in order.
    pub commands: Vec<(usize, u8)>,
    /// TX and RX descriptor fetch log, channel and raw words.
    pub fetched: Vec<(usize, [u32; 4])>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Idle, unallocated instance.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0x4000),
            regs: vec![0; 4096].into_boxed_slice(),
            state: [0; 3],
            command: None,
            fault: None,
            ignored: None,
            locked: false,
            spi: spi_model::TargetBus::default(),
            i2c: i2c_model::TargetBus::new(),
            uart_in: VecDeque::new(),
            uart_out: Vec::new(),
            commands: Vec::new(),
            fetched: Vec::new(),
        }
    }
    /// Model configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Arm the next matching operation or raise an interrupt.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Ignore(off) => self.ignored = Some(off),
            Injection::General(code) => self.put(CNTXT_GPII_IRQ_STTS, code),
            Injection::Global(log) => {
                self.put(ERROR_LOG, log);
                self.put(CNTXT_GLOB_IRQ_STTS, 1);
            }
            _ => self.fault = Some(f),
        }
    }
    /// Allow a held command to complete.
    pub fn release(&mut self) {
        if let Some(c) = &mut self.command {
            c.hold = false;
        }
    }
    /// Channel states in TX, RX and event order.
    pub const fn states(&self) -> [u8; 3] {
        self.state
    }
    /// Current serial lock.
    pub const fn locked(&self) -> bool {
        self.locked
    }
    /// Read a raw word.
    pub fn reg(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    fn put(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    fn irq(&self) -> u32 {
        let mut pending = 0;
        for (bit, source, mask) in sources() {
            if self.reg(source) & self.reg(mask) != 0 {
                pending |= bit;
            }
        }
        self.reg(CNTXT_TYPE_IRQ_MSK) & pending
    }
    fn launch(&mut self, channel: usize, op: u8) {
        if channel > 2 || self.command.is_some() {
            self.inject(Injection::General(4));
            return;
        }
        self.commands.push((channel, op));
        let hold = self.fault == Some(Injection::HoldCommand);
        let reject = self.fault == Some(Injection::RejectCommand);
        if hold || reject {
            self.fault = None;
        }
        self.command = Some(Command {
            channel,
            op,
            remaining: self.cfg.command_delay,
            hold,
            reject,
        });
    }
    fn advance(&mut self) {
        let Some(c) = &mut self.command else {
            return;
        };
        if c.hold {
            return;
        }
        if c.remaining != 0 {
            c.remaining -= 1;
            return;
        }
        let cmd = self.command.take().unwrap();
        let i = cmd.channel;
        let was = self.state[i];
        let state = if cmd.reject {
            15
        } else {
            match (cmd.op, was) {
                (0, 0) | (9, 1 | 3 | 15) => 1,
                (1, 1 | 3) if i < 2 && self.state[2] == 1 => 2,
                (2, 2) => 3,
                (10, 1 | 15) => 0,
                (32..=34, 2) if i == 1 => 2,
                _ => 15,
            }
        };
        self.state[i] = state;
        if cmd.op == 9 {
            self.i2c.stop();
            self.spi.deselect();
            self.locked = false;
        }
        let r = if i == 2 {
            EV_CNTXT_0
        } else {
            CH_CNTXT_0.at(i, 128)
        };
        self.put(r, (self.reg(r) & !0xf0_0000) | (u32::from(state) << 20));
        if i == 2 {
            self.put(CNTXT_SRC_EV_CH_IRQ, 1);
        } else {
            self.put(
                CNTXT_SRC_GPII_CH_IRQ,
                self.reg(CNTXT_SRC_GPII_CH_IRQ) | (1 << i),
            );
        }
    }
    fn address(&self, base: Reg<u32>) -> u64 {
        u64::from(self.reg(base)) | u64::from(self.reg(base.at(1, 4))) << 32
    }
    fn fetch(&mut self, cx: &Ctx, i: usize) -> Option<Element> {
        let rp = CH_RING_RP_LSB.at(i, 128);
        let pos = self.reg(rp);
        let tail = self.reg(CH_RING_WP_LSB.at(i, 128));
        if pos == tail {
            return None;
        }
        let base = self.address(CH_RING_BASE_LSB.at(i, 128));
        let size = self.reg(CH_R_LENGTH.at(i, 128));
        let off = pos.wrapping_sub(base as u32);
        if off >= size || off & 15 != 0 || size < 64 {
            self.inject(Injection::General(2));
            return None;
        }
        let ptr = base + u64::from(off);
        let w = core::array::from_fn(|k| cx.read_u32_le(BusAddr(ptr + 4 * k as u64)));
        self.fetched.push((i, w));
        self.put(rp, (base as u32) + ((off + 16) % size));
        Some(Element {
            ptr,
            index: off >> 4,
            w,
        })
    }
    /// Produce a raw event for malformed-record and overrun tests.
    pub fn event(&mut self, cx: &mut Ctx, record: [u32; 4]) {
        let base = self.address(EV_RING_BASE_LSB);
        let size = self.reg(EV_R_LENGTH);
        let pos = self.reg(EV_RING_RP_LSB);
        let off = pos.wrapping_sub(base as u32);
        if pos == self.reg(EV_RING_WP_LSB) || off >= size || off & 15 != 0 {
            self.inject(Injection::Global(0x4000));
            return;
        }
        for (i, value) in record.into_iter().enumerate() {
            cx.write_u32_le(BusAddr(base + u64::from(off) + 4 * i as u64), value);
        }
        self.put(EV_RING_RP_LSB, (base as u32) + ((off + 16) % size));
        self.put(CNTXT_SRC_IEOB_IRQ, 1);
    }
    fn tce(
        &mut self,
        cx: &mut Ctx,
        channel: u8,
        e: Element,
        total: usize,
        status: u16,
        fault: Option<Injection>,
    ) {
        if e.w[3] & 0x300 == 0 {
            return;
        }
        let code = if status != 0 {
            16
        } else if e.w[3] & 0x100 != 0 {
            4
        } else {
            2
        };
        let mut len = if self.cfg.chain_total { total } else { e.len() } as u32;
        if fault == Some(Injection::Short) {
            len = len.saturating_sub(1);
        }
        let channel = if fault == Some(Injection::InvalidChannel) {
            2
        } else {
            channel
        };
        let delta = u64::from(fault == Some(Injection::WrongPointer));
        let (payload, ty, meta) = if e.kind() == 0x11 {
            // The field has four bits.
            (
                e.address(),
                0x30,
                len.min(8) | ((e.index + delta as u32) << 8),
            )
        } else {
            (e.ptr + delta * 16, 0x22, len)
        };
        self.event(
            cx,
            [
                payload as u32,
                (payload >> 32) as u32,
                meta | code << 24,
                u32::from(channel) << 24 | ty << 16 | u32::from(status),
            ],
        );
    }
    fn serial(&mut self, cx: &mut Ctx, go: Element, data: &[u8], rx: Option<Element>) -> u16 {
        let mut result = vec![0; rx.map_or(0, Element::len)];
        let protocol = (self.reg(CH_SCRATCH_0) >> 4) & 15;
        let keep = go.w[0] & (1 << 26) != 0;
        let op = go.w[0] & 31;
        match protocol {
            1 => {
                self.spi.select(((go.w[0] >> 8) & 7) as u8);
                for i in 0..data.len().max(result.len()) {
                    let byte = self.spi.exchange(data.get(i).copied().unwrap_or(0));
                    if let Some(out) = result.get_mut(i) {
                        *out = byte;
                    }
                }
                if !keep {
                    self.spi.deselect();
                }
            }
            2 => {
                self.uart_out.extend_from_slice(data);
                for byte in &mut result {
                    *byte = self.uart_in.pop_front().unwrap_or(0);
                }
            }
            3 => {
                let addr = i2c::Addr::new(((go.w[0] >> 8) & 127) as u8);
                if !self.i2c.start(addr, op == 2) || !data.iter().all(|&v| self.i2c.write(v)) {
                    self.i2c.stop();
                    return 1 << 6;
                }
                for byte in &mut result {
                    *byte = self.i2c.read();
                }
                if !keep {
                    self.i2c.stop();
                }
            }
            _ => return 1 << 8,
        }
        if let Some(dest) = rx {
            cx.write(BusAddr(dest.address()), &result);
        }
        0
    }
    fn execute(&mut self, cx: &mut Ctx) {
        if self.state != [2, 2, 1] {
            self.inject(Injection::General(4));
            return;
        }
        let fault = self.fault.take();
        match fault {
            Some(Injection::Stall) => return,
            Some(Injection::Stale) => self.event(cx, [0, 0, 0, 0xff_0000]),
            Some(Injection::Notify(status)) => self.event(cx, [status, 0x1234, 1, 0x31_0000]),
            _ => {}
        }
        let Some(first) = self.fetch(cx, 0) else {
            self.inject(Injection::General(2));
            return;
        };
        if matches!(first.kind(), 0x30 | 0x31) {
            // A serial status failure belongs to the next bus operation.
            if matches!(fault, Some(Injection::Status(_) | Injection::Short)) {
                self.fault = fault;
            }
            self.locked = first.kind() == 0x30;
            self.tce(cx, 0, first, 0, 0, fault);
            return;
        }
        if first.kind() != 0x22 || first.w[3] & 1 == 0 || first.w[2].is_multiple_of(4096) {
            self.inject(Injection::General(1));
            return;
        }
        let Some(go) = self.fetch(cx, 0).filter(|e| e.kind() == 0x20) else {
            self.inject(Injection::General(1));
            return;
        };
        let mut tx = go;
        let mut data = vec![];
        while tx.w[3] & 1 != 0 {
            let Some(next) = self
                .fetch(cx, 0)
                .filter(|e| matches!(e.kind(), 0x10 | 0x11))
            else {
                self.inject(Injection::General(1));
                return;
            };
            // Only the end of a chain may ask for an event. The vendor
            // driver keeps chained memory in whole 16-byte units.
            let chained = next.w[3] & 1 != 0;
            let units =
                next.kind() == 0x11 || (next.address() | next.len() as u64).trailing_zeros() >= 4;
            if chained && (next.w[3] & 0x300 != 0 || !units) {
                self.inject(Injection::General(1));
                return;
            }
            data.extend(next.data(cx));
            tx = next;
        }
        let total = data.len();
        let rx = if go.w[3] & (1 << 11) != 0 {
            let Some(dest) = self.fetch(cx, 1).filter(|e| e.kind() == 0x10) else {
                self.inject(Injection::General(1));
                return;
            };
            Some(dest)
        } else {
            None
        };
        let status = if let Some(Injection::Status(code)) = fault {
            code
        } else {
            self.serial(cx, go, &data, rx)
        };
        if self.cfg.tx_first {
            self.tce(cx, 0, tx, total, status, fault);
        }
        if let Some(dest) = rx {
            self.tce(cx, 1, dest, dest.len(), status, fault);
        }
        if !self.cfg.tx_first {
            self.tce(cx, 0, tx, total, status, fault);
        }
        if fault == Some(Injection::BadCursor) {
            self.put(EV_RING_RP_LSB, self.reg(EV_RING_RP_LSB) | 1);
        }
    }
}
fn sources() -> [(u32, Reg<u32>, Reg<u32>); 5] {
    [
        (1, CNTXT_SRC_GPII_CH_IRQ, CNTXT_SRC_CH_IRQ_MSK),
        (2, CNTXT_SRC_EV_CH_IRQ, CNTXT_SRC_EV_CH_IRQ_MSK),
        (4, CNTXT_GLOB_IRQ_STTS, CNTXT_GLOB_IRQ_EN),
        (8, CNTXT_SRC_IEOB_IRQ, CNTXT_SRC_IEOB_IRQ_MSK),
        (64, CNTXT_GPII_IRQ_STTS, CNTXT_GPII_IRQ_EN),
    ]
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _cx: &mut Ctx, off: usize) -> u32 {
        if off == CNTXT_TYPE_IRQ.offset {
            self.advance();
            return self.irq();
        }
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if self.ignored == Some(off) {
            self.ignored = None;
            return;
        }
        if off == CH_CMD.offset || off == EV_CH_CMD.offset {
            let i = if off == CH_CMD.offset {
                (v & 255) as usize
            } else {
                2
            };
            self.launch(i, (v >> 24) as u8);
            return;
        }
        for (clear, source) in [
            (CNTXT_SRC_CH_IRQ_CLR, CNTXT_SRC_GPII_CH_IRQ),
            (CNTXT_SRC_EV_CH_IRQ_CLR, CNTXT_SRC_EV_CH_IRQ),
            (CNTXT_SRC_IEOB_IRQ_CLR, CNTXT_SRC_IEOB_IRQ),
            (CNTXT_GLOB_IRQ_CLR, CNTXT_GLOB_IRQ_STTS),
            (CNTXT_GPII_IRQ_CLR, CNTXT_GPII_IRQ_STTS),
        ] {
            if off == clear.offset {
                self.put(source, self.reg(source) & !v);
                return;
            }
        }
        if off == ERROR_LOG_CLR.offset {
            self.put(ERROR_LOG, 0);
            return;
        }
        for i in 0..3 {
            let base = if i == 2 {
                EV_CNTXT_0
            } else {
                CH_CNTXT_0.at(i, 128)
            };
            if off == base.offset {
                self.put(base, (v & !0xf0_0000) | u32::from(self.state[i]) << 20);
                return;
            }
            if off == base.offset + 8 {
                self.regs[(off + 8) / 4] = v;
                self.regs[(off + 16) / 4] = v;
            }
            let db = if i == 2 {
                EV_CH_DOORBELL_0
            } else {
                CH_DOORBELL_0.at(i, 8)
            };
            if off == db.offset {
                self.regs[(base.offset + 24) / 4] = v;
                if i == 0 {
                    self.execute(cx);
                }
            }
        }
        self.regs[off / 4] = v;
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.irq() != 0)
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        if self.presence.is_present() {
            self.i2c.tick(cx.now())
        } else {
            None
        }
    }
}

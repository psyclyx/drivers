//! HWKM transport, permissions and staging-slot model. There is no
//! cryptographic operation here. Use synthetic inputs only, as the
//! simulator may capture the command port in register traces.
#![forbid(unsafe_code)]
use core::time::Duration;
use hw::{Instant, time::us};
use qcom_hwkm::{
    regs as r,
    wire::{Header, Operation},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;
/// Storage slave model aperture.
pub const SLAVE_BASE: usize = 0x10000;
/// ICE configuration table aperture.
pub const ICE_BASE: usize = 0x20000;
/// One of the independently mapped model apertures.
pub type Window = hw::Window<sim::SimMmio<Model>>;
/// Bind a key manager to the capabilities of a modeled storage host.
/// The caller starts the manager after the engine passes self-test.
pub fn attach(
    s: &sim::Sim<Model>,
    p: qcom_hwkm::Profile,
    cfg: qcom_hwkm::Config,
) -> (qcom_hwkm::Master<Window>, qcom_hwkm::Controller<Window>) {
    let window = |base| hw::Window::new(s.mmio(), base);
    (
        qcom_hwkm::Master::new(window(0)),
        qcom_hwkm::Controller::new(window(SLAVE_BASE), window(ICE_BASE), p, cfg),
    )
}

/// Register map including the master at offset zero.
pub fn map() -> hw::RegMap {
    static MAP: std::sync::LazyLock<Vec<hw::RegInfo>> = std::sync::LazyLock::new(|| {
        [
            (0, r::MASTER),
            (SLAVE_BASE, r::SLAVE),
            (ICE_BASE, r::ICE_LUT),
        ]
        .into_iter()
        .flat_map(|(base, table)| {
            table.iter().map(move |r| hw::RegInfo {
                offset: r.offset + base,
                ..*r
            })
        })
        .collect()
    });
    &MAP
}
/// Device parameters.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Time to finish self-tests.
    pub bist: Duration,
    /// Single command latency.
    pub latency: Duration,
    /// Synthetic software derivation output.
    pub software: [u8; 32],
    /// Permission reset state, for firmware provisioned hosts.
    pub permissions: [u32; 5],
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            bist: us(2),
            latency: us(3),
            software: core::array::from_fn(|i| i as u8),
            permissions: [0; 5],
        }
    }
}
/// Device-side faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// BIST error.
    SelfTest,
    /// Stalled self-test.
    Boot,
    /// No FIFO space.
    Full,
    /// Hold completions until released.
    Busy,
    /// Fail the next matching command.
    Reject(Operation, u32),
    /// Return an incompatible child policy once.
    Policy,
    /// Change the word count of the next reply by one.
    Extra,
    /// Latch a port error on completion.
    Syndrome(u32),
    /// Ignore the next write at the absolute offset.
    Ignore(usize),
}
#[derive(Default)]
struct Bank {
    ctl: u32,
    irq: u32,
    mask: u32,
    esr: u32,
    cmd: Vec<u32>,
    rsp: VecDeque<u32>,
    pending: Option<(Instant, Vec<u32>, u32)>,
}
impl Bank {
    fn complete(&mut self, now: Instant, busy: bool) -> Option<Instant> {
        if busy {
            return None;
        }
        let when = self.pending.as_ref()?.0;
        if now < when {
            return Some(when);
        }
        if let Some((_, words, syndrome)) = self.pending.take() {
            self.esr |= syndrome;
            self.rsp.extend(words);
            self.irq |= r::CMD_DONE_BIT | r::RSP_FIFO_NOT_EMPTY;
        }
        None
    }
    fn read(&mut self, o: usize, full: bool) -> u32 {
        match o {
            0 => self.ctl,
            4 => {
                let room = if full || self.pending.is_some() {
                    0
                } else {
                    31_usize.saturating_sub(self.cmd.len())
                };
                ((room as u32) << 14) | ((self.rsp.len().min(31) as u32) << 9)
            }
            8 => self.irq,
            12 => self.mask,
            16 => self.esr,
            0x5c => self.rsp.pop_front().unwrap_or_else(|| {
                self.irq |= r::UNDERFLOW;
                0
            }),
            _ => 0,
        }
    }
    fn write(&mut self, o: usize, v: u32) -> Option<Vec<u32>> {
        match o {
            0 => {
                self.ctl = v;
                if v & r::CMD_FIFO_CLEAR_BIT != 0 {
                    self.cmd.clear();
                }
            }
            8 => self.irq &= !v,
            12 => self.mask = v,
            16 => self.esr &= !v,
            0x1c if self.ctl & 3 == 1 && self.pending.is_none() && self.cmd.len() < 31 => {
                self.cmd.push(v);
                let n = (self.cmd[0] >> 27) + ((self.cmd[0] >> 22) & 31);
                if self.cmd.len() == n as usize {
                    return Some(core::mem::take(&mut self.cmd));
                }
            }
            0x1c => self.esr |= 1,
            _ => {}
        }
        None
    }
}
/// Two polled banks and a storage engine. Stores only slot validity
/// and software fixtures between commands.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    inj: Option<Injection>,
    banks: [Bank; 2],
    mode: u32,
    recv: u32,
    transport: u32,
    ready: Option<Instant>,
    permissions: [u32; 5],
    slots: [bool; 160],
    lut: [u32; 65],
    commands: Vec<Header>,
    violations: usize,
}
impl Model {
    /// Reset state.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            permissions: cfg.permissions,
            cfg,
            presence: Presence::new(ICE_BASE + 0x7000),
            inj: None,
            banks: Default::default(),
            mode: 0x10,
            recv: 0,
            transport: 0,
            ready: None,
            slots: [false; 160],
            lut: [0; 65],
            commands: vec![],
            violations: 0,
        }
    }
    /// Configured device properties.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Change fault mode.
    pub fn inject(&mut self, f: Injection) {
        self.inj = Some(f);
    }
    /// Resume operations after a stall.
    pub fn clear_faults(&mut self) {
        self.inj = None;
    }
    /// Lose all apertures.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Physical power cycle.
    pub fn reset(&mut self) {
        *self = Self::new(self.cfg.clone());
    }
    /// Stale words left by firmware.
    pub fn preload(&mut self, master: bool, words: &[u32]) {
        let b = &mut self.banks[usize::from(!master)];
        b.rsp
            .extend(words.iter().copied().take(31 - b.rsp.len().min(31)));
        b.irq |= r::CMD_DONE_BIT | r::RSP_FIFO_NOT_EMPTY;
    }
    /// Completed submissions. Header metadata only.
    pub fn commands(&self) -> &[Header] {
        &self.commands
    }
    /// Read slot validity without exposing key data.
    pub fn valid(&self, n: u8) -> bool {
        self.slots.get(usize::from(n)) == Some(&true)
    }
    /// Logical slot configuration.
    pub fn lut(&self, n: u8) -> Option<u32> {
        self.lut.get(usize::from(n)).copied()
    }
    /// Storage bank grants.
    pub const fn permissions(&self) -> [u32; 5] {
        self.permissions
    }
    /// Whether broadcast reception is armed.
    pub const fn receiving(&self) -> bool {
        self.recv & r::TPKEY_EN != 0
    }
    /// Premature activation or invalidation under a live LUT.
    pub const fn violations(&self) -> usize {
        self.violations
    }
    fn granted(&self, n: usize) -> bool {
        self.permissions
            .get(n / 32)
            .is_some_and(|v| v & (1 << (n % 32)) != 0)
    }
    fn boot(&self, now: Instant) -> u32 {
        if self.ready.is_none_or(|end| end > now) || self.inj == Some(Injection::Boot) {
            return 0;
        }
        r::BOOT_READY
            | if self.inj == Some(Injection::SelfTest) {
                0x2000
            } else {
                0
            }
    }
    fn interpret(&mut self, port: usize, h: Header, words: &[u32]) -> u32 {
        let d = usize::from(h.dest);
        if words.last() != Some(&0) || self.mode != 6 {
            return 1;
        }
        if port == 0 {
            if words == [0x1000_0147, 0] && self.recv == 0x192 && self.granted(146) {
                self.slots[146] = true;
                self.transport = 1;
                return 0;
            }
            return 2;
        }
        if !self.granted(d) {
            return 3;
        }
        let pair = (10..140).contains(&d) && d % 2 == 0 && self.granted(d + 1);
        match h.op {
            Operation::Transport => return 4,
            Operation::Clear => {
                if words.len() != 2
                    || h.context != 0
                    || h.source != 0
                    || !(h.flag && pair || !h.flag && (140..=141).contains(&d))
                {
                    return 5;
                }
                if pair && self.lut[(d - 10) / 2] != 0 {
                    self.violations += 1;
                    return 6;
                }
                if !self.slots[d] && (!pair || !self.slots[d + 1]) {
                    return 0x1000;
                }
                self.slots[d] = false;
                if pair {
                    self.slots[d + 1] = false;
                }
            }
            Operation::Unwrap => {
                if words[0] != 0x9812_5184
                    || words[17] >> 24 != 0
                    || self.slots[140]
                    || !self.slots[146]
                {
                    return 7;
                }
                self.slots[140] = true;
            }
            Operation::Derive => {
                if !self.slots[140]
                    || !self.granted(140)
                    || !h.flag
                    || h.source != 140
                    || h.length != 7
                    || self.slots[d]
                {
                    return 8;
                }
                let (policy, ctx): (u32, &[u8]) = if d == 141 {
                    (0x1700_8050, b"raw secret\0\0\0\0\0\0")
                } else if pair && !self.slots[d + 1] {
                    (0x4300_8250, b"inline encryption key\0\0\0")
                } else {
                    return 9;
                };
                if words[1..6] != [policy, 2, 0x2000, 0, 0x4000]
                    || !words[6..words.len() - 1]
                        .iter()
                        .flat_map(|w| w.to_le_bytes())
                        .eq(ctx
                            .as_chunks::<8>()
                            .0
                            .iter()
                            .flat_map(|c| c.iter().copied().rev()))
                {
                    return 10;
                }
                self.slots[d] = true;
                if pair {
                    self.slots[d + 1] = true;
                }
            }
            Operation::ReadSoftware => {
                if words[0] != 0x6000_11a6 || words[1..].iter().any(|&w| w != 0) || !self.slots[141]
                {
                    return 11;
                }
            }
        }
        0
    }
    fn submit(&mut self, cx: &mut Ctx, port: usize, words: &[u32]) {
        let Some(h) = Header::parse(words[0]) else {
            self.banks[port].esr |= 2;
            return;
        };
        self.commands.push(h);
        let code = if let Some(Injection::Reject(op, code)) = self.inj
            && op == h.op
        {
            self.inj = None;
            code
        } else {
            self.interpret(port, h, words)
        };
        let mut reply = vec![words[0], code];
        if h.op == Operation::ReadSoftware {
            let policy = if self.inj == Some(Injection::Policy) {
                self.inj = None;
                0x4300_8250
            } else {
                0x1700_8050
            };
            reply.extend([policy, 2]);
            for bytes in self.cfg.software.rchunks_exact(4) {
                reply.push(if code == 0 {
                    u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
                } else {
                    0
                });
            }
        }
        if self.inj == Some(Injection::Extra) {
            reply.push(0);
            self.inj = None;
        }
        let esr = if let Some(Injection::Syndrome(v)) = self.inj {
            self.inj = None;
            v
        } else {
            0
        };
        let when = cx.now() + self.cfg.latency;
        self.banks[port].pending = Some((when, reply, esr));
        cx.wake_at(when);
    }
    fn port(o: usize) -> Option<(usize, usize)> {
        if (0x4000..0x4060).contains(&o) {
            Some((0, o - 0x4000))
        } else if (SLAVE_BASE + 0x2000..SLAVE_BASE + 0x2060).contains(&o) {
            Some((1, o - SLAVE_BASE - 0x2000))
        } else {
            None
        }
    }
    fn lut_slot(o: usize) -> Option<usize> {
        let rel = o.checked_sub(ICE_BASE + 0x4040)?;
        (rel % 128 == 0 && rel / 128 < 65).then_some(rel / 128)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if let Some((port, reg)) = Self::port(o) {
            let bank = &mut self.banks[port];
            bank.complete(cx.now(), self.inj == Some(Injection::Busy));
            return bank.read(reg, self.inj == Some(Injection::Full));
        }
        if let Some(n) = Self::lut_slot(o) {
            return self.lut[n];
        }
        match o.wrapping_sub(SLAVE_BASE) {
            0x1000 => self.mode,
            0x1004 => self.boot(cx.now()),
            0x101c => self.recv,
            0x1020 => self.transport,
            x @ 0x5000..=0x5010 => self.permissions[(x - 0x5000) / 4],
            _ => 0,
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if self.inj == Some(Injection::Ignore(o)) {
            self.inj = None;
            return;
        }
        if let Some((port, reg)) = Self::port(o) {
            if let Some(words) = self.banks[port].write(reg, v) {
                self.submit(cx, port, &words);
            }
            return;
        }
        if let Some(n) = Self::lut_slot(o) {
            if v != 0
                && (!self.slots[10 + n * 2]
                    || !self.slots[11 + n * 2]
                    || self.slots[140]
                    || self.slots[141]
                    || v & 0x8000_0000 == 0
                    || !(v as u8).is_power_of_two())
            {
                self.violations += 1;
            }
            self.lut[n] = v;
            return;
        }
        match o.wrapping_sub(SLAVE_BASE) {
            0x1000 => {
                self.mode = v;
                if v == 7 {
                    self.ready = Some(cx.now() + self.cfg.bist);
                }
            }
            0x101c => self.recv = v,
            x @ 0x5000..=0x5010 => self.permissions[(x - 0x5000) / 4] = v,
            _ => {}
        }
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
        self.presence.is_present() && (self.banks.iter().any(|b| b.irq & b.mask != 0))
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let busy = self.inj == Some(Injection::Busy);
        self.banks
            .iter_mut()
            .filter_map(|b| b.complete(cx.now(), busy))
            .min()
    }
}

//! Secure firmware model. A simulator-only register pair makes the
//! exception boundary observable to probe's fence and removal audits.
#![forbid(unsafe_code)]
pub mod fixture;
use hw::{BusAddr, Instant};
use qcom_scm::wire::EXT_ARGS;
use scm::{Arg, Command, Mode, Reply, Request, service};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use smccc::{Function, Registers};
pub use smccc_model::{COMPLETE, CONDUIT, ENTER};
use std::collections::VecDeque;
/// Decoded service request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Invocation {
    /// Call identifier.
    pub function: Function,
    /// Argument types and count.
    pub info: u32,
    /// Register and indirect arguments.
    pub arguments: [u64; 10],
}

impl Invocation {
    /// Recover a checked descriptor from register and indirect arguments.
    /// Standard and nonretrying calls share the same wire encoding.
    pub fn request(&self) -> Option<Request> {
        let f = self.function;
        let cmd = Command::new(f.owner(), (f.number() >> 8) as u8, f.number() as u8)?;
        let n = (self.info & 15) as usize;
        let mut args = [Arg::Value(0); scm::MAX_ARGS];
        for (i, a) in args.get_mut(..n)?.iter_mut().enumerate() {
            let word = self.arguments[i];
            *a = match (self.info >> (4 + 2 * i)) & 3 {
                0 => Arg::Value(word),
                1 => Arg::ReadOnly(BusAddr(word)),
                2 => Arg::ReadWrite(BusAddr(word)),
                _ => Arg::BufferValue(word),
            };
        }
        let mode = if f.kind() == smccc::Kind::Fast {
            Mode::Fast
        } else {
            Mode::Standard
        };
        let r = Request::from_slice(cmd, &args[..n]).ok()?.with_mode(mode);
        (r.arginfo() == self.info && *r.words() == self.arguments).then_some(r)
    }
}
type Responder = Box<dyn FnMut(&mut Ctx, &Request) -> Option<Reply> + Send>;
/// Response to the next supported call.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Reject as busy.
    Busy,
    /// Interrupt and return a6.
    Interrupt(u64),
    /// Return a transport code.
    Status(i32),
    /// Supply the three service results.
    Response([u64; 3]),
}

/// Firmware profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Accepted calling convention.
    pub width: smccc::Width,
    /// Supports the discovery mechanism.
    pub available: bool,
}

/// Model state including raw calls and separately decoded arguments.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    input: Registers,
    output: Registers,
    awaiting: Option<Registers>,
    events: VecDeque<Injection>,
    service: Option<Responder>,
    /// Raw calls with virtual timestamps, including continuations.
    pub frames: Vec<(Instant, Registers)>,
    /// Initial requests only, with extended parameters read by firmware.
    pub requests: Vec<Invocation>,
    /// All continuations preserved the expected inputs.
    pub valid: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig {
            width: smccc::Width::Smc64,
            available: true,
        })
    }
}
impl Model {
    /// Firmware with explicit call width.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(8),
            input: [0; 8],
            output: [0; 8],
            awaiting: None,
            events: VecDeque::new(),
            service: None,
            frames: Vec::new(),
            requests: Vec::new(),
            valid: true,
        }
    }
    /// Active profile.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Add a scripted response.
    pub fn inject(&mut self, x: Injection) {
        self.events.push_back(x);
    }
    /// Handle completed calls using device-visible memory. Scripted
    /// injections take precedence. Return `None` to use the firmware defaults.
    pub fn respond_with(
        &mut self,
        f: impl FnMut(&mut Ctx, &Request) -> Option<Reply> + Send + 'static,
    ) {
        self.service = Some(Box::new(f));
    }
    /// Remove the service conduit.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn decode(&mut self, cx: &Ctx) -> Option<Invocation> {
        let v = self.input;
        let function = Function::parse(v[0] as u32)?;
        if function.width() != self.cfg.width || !self.cfg.available {
            return None;
        }
        let info = v[1] as u32;
        let n = info & 15;
        if n > 10 || info >> (4 + 2 * n) != 0 || v[6] != 0 || v[7] != 0 {
            self.valid = false;
            return None;
        }
        let mut arguments = [0u64; 10];
        arguments[..4].copy_from_slice(&v[2..6]);
        if n > 4 {
            let addr = BusAddr(v[5]);
            for (i, dst) in arguments[3..].iter_mut().enumerate() {
                *dst = match function.width() {
                    smccc::Width::Smc64 => cx.read_u64_le(addr.offset(i as u64 * 8)),
                    smccc::Width::Smc32 => u64::from(cx.read_u32_le(addr.offset(i as u64 * 4))),
                };
            }
            if function.width() == smccc::Width::Smc32 {
                for i in EXT_ARGS..EXT_ARGS * 2 {
                    self.valid &= cx.read_u32_le(addr.offset(i as u64 * 4)) == 0;
                }
            }
        }
        self.valid &= arguments[n as usize..].iter().all(|&x| x == 0);
        Some(Invocation {
            function,
            info,
            arguments,
        })
    }
    fn run(&mut self, cx: &mut Ctx) {
        self.frames.push((cx.now(), self.input));
        self.output = [0; 8];
        if let Some(expected) = self.awaiting.take() {
            if self.input != expected {
                self.valid = false;
                self.output[0] = u64::MAX;
                return;
            }
        } else if let Some(call) = self.decode(cx) {
            self.requests.push(call);
        } else {
            self.output[0] = u64::MAX;
            return;
        }
        match self.events.pop_front() {
            Some(Injection::Busy) => self.output[0] = (-12i64).cast_unsigned(),
            Some(Injection::Status(n)) => self.output[0] = i64::from(n).cast_unsigned(),
            Some(Injection::Response(a)) => self.output[1..4].copy_from_slice(&a),
            Some(Injection::Interrupt(cookie)) => {
                self.output[0] = 1;
                self.output[6] = cookie;
                let mut expected = self.input;
                expected[0] = 1;
                expected[6] = cookie;
                self.awaiting = Some(expected);
            }
            None => {
                let Some(r) = self.requests.last().and_then(Invocation::request) else {
                    self.valid = false;
                    self.output[0] = u64::MAX;
                    return;
                };
                if let Some(Reply(reply)) = self.service.as_mut().and_then(|f| f(cx, &r)) {
                    self.output[1..4].copy_from_slice(&reply);
                } else if matches!(r.command, service::INFO_AVAILABLE | service::PAS_SUPPORTED) {
                    self.output[1] = 1;
                }
            }
        }
    }
}
impl DwordRegs for Model {
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o == ENTER.offset {
            self.valid &= u64::from(v) == self.input[0];
            self.run(cx);
        }
    }
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        u32::from(o == COMPLETE.offset)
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
        false
    }
}
/// SMC adapter using the simulator's DMA-visible boundary.
pub type Conduit<'a, M> = smccc_model::Conduit<'a, M, Model>;
impl smccc_model::Endpoint for Model {
    fn input(&mut self, frame: Registers) {
        self.input = frame;
    }
    fn output(&self) -> Registers {
        self.output
    }
}

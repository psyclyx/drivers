//! Simulated FastRPC DSP with shared-memory argument processing, mapping
//! lifetime, control handles, polling, out-of-order replies and link faults.
//! All published pages must be backed by the same simulator as the port.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use fastrpc::{Context, Invocation, Reply, SESSION, Signal};
use hw::Kind;
use ipc::Packet;
use qcom_fastrpc::{Domain, Protocol, Space};
use sim::{Ctx, Device, Presence, Sim, Width};
use std::collections::{BTreeMap, VecDeque};
mod dma;
mod service;
pub use dma::Request;
/// Simulated response policy.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum ReplyMode {
    /// Original RPMsg reply.
    #[default]
    Normal,
    /// Original response after one advance scheduling hint.
    Wake(u32),
    /// Earliest result followed by the shared memory word.
    Early,
    /// Earliest result followed by an extended final result.
    EarlyFinal,
    /// Shared memory word only on eligible mainline calls.
    Poll,
}
/// Channel profile and behavior.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Shared data layout and response profile.
    pub protocol: Protocol,
    /// Address decoding.
    pub space: Space,
    /// Responses for commands.
    pub replies: ReplyMode,
    /// Number of initial send attempts to refuse.
    pub busy: usize,
    /// Number of empty polls before each response.
    pub latency: usize,
    /// Hold file descriptors until a manual release.
    pub retain: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            protocol: Protocol::Downstream,
            space: Space::Direct,
            replies: ReplyMode::Normal,
            busy: 0,
            latency: 0,
            retain: false,
        }
    }
}
/// Fault applied once to the next accepted request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Return an explicit DSP status before processing the call.
    Reject(i32),
    /// Suppress the response after processing the call.
    Missing,
    /// Short response.
    Length,
    /// Overwrite a byte in argument record zero.
    Argument,
    /// Damage the page list.
    Page,
    /// Report an invalid released file descriptor.
    Release,
    /// Duplicate a released file descriptor in the return list.
    Duplicate,
    /// Override a map result.
    Alias(u64),
    /// Emit an old token first.
    Stale,
}
/// A peer process key, consisting of the client and secondary bit.
pub type Process = (u32, bool);
/// Peer firmware. User methods mirror concatenated ordinary and DMA
/// inputs to the declared outputs. Service calls update process state.
pub struct Model {
    /// Current behavior.
    pub config: ModelConfig,
    /// One-shot fault.
    pub fault: Option<Fault>,
    /// Issued calls and their original arguments.
    pub history: Vec<Request>,
    /// Pending replies which may be reordered or delayed.
    pub queue: VecDeque<Vec<u8>>,
    /// Attached process domains.
    pub processes: BTreeMap<Process, Domain>,
    /// Current process mappings by alias and size.
    pub maps: BTreeMap<(Process, u64), u64>,
    /// CPU information last announced to the utilities service.
    pub cpu_info: Option<u64>,
    /// Capability values, starting with attribute one.
    pub capabilities: Vec<u32>,
    /// One-shot descriptor release list, in addition to automatic releases.
    pub releases: Vec<u64>,
    /// Signals the host raised, by client and number.
    pub signals: Vec<(u32, u32)>,
    /// Number of transport operations.
    pub accesses: usize,
    gone_at: Option<usize>,
    present: Presence,
    next_alias: u64,
    delay: usize,
}
impl Model {
    /// Create an idle peer.
    #[must_use]
    pub fn new(config: ModelConfig) -> Self {
        Self {
            config,
            fault: None,
            history: Vec::new(),
            queue: VecDeque::new(),
            processes: BTreeMap::new(),
            maps: BTreeMap::new(),
            cpu_info: None,
            capabilities: Vec::new(),
            releases: Vec::new(),
            signals: Vec::new(),
            accesses: 0,
            gone_at: None,
            present: Presence::new(0),
            next_alias: 0x8200_0000,
            delay: 0,
        }
    }
    /// Simulate a confirmed protection-domain teardown. Keep any queued
    /// responses in flight so that the host sees old context identities.
    pub fn reset_process(&mut self, process: Process) {
        self.processes.remove(&process);
        self.maps.retain(|(owner, _), _| *owner != process);
    }
    /// Current channel behavior.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Apply a fault to the next accepted request.
    pub const fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Vanish on a one-based packet access.
    pub fn vanish_at(&mut self, access: usize) {
        self.gone_at = Some(access);
    }
    /// Remove the endpoint without completing pending calls.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    fn access(&mut self) -> Result<(), Kind> {
        self.accesses += 1;
        if self.gone_at == Some(self.accesses) {
            self.vanish();
        }
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        Ok(())
    }
    /// Queue an unsolicited response.
    pub fn post(&mut self, reply: Reply) {
        let mut bytes = [0; fastrpc::EXTENDED];
        let n = reply.write(&mut bytes).unwrap();
        self.queue.push_back(bytes[..n].to_vec());
    }
    fn reply(&mut self, cx: &mut Ctx, req: &Request, fault: Option<Fault>, status: i32) {
        let msg = req.message;
        let response = Reply::normal(msg.context, status);
        let extended = |signal| Reply {
            signal: Some(signal),
            ..response
        };
        match fault {
            Some(Fault::Missing) => return,
            Some(Fault::Length) => {
                self.queue.push_back(vec![0; 11]);
                return;
            }
            Some(Fault::Stale) => self.post(Reply::normal(
                Context::from_raw(msg.context.raw() ^ (1 << 16)),
                status,
            )),
            _ => (),
        }
        match self.config.replies {
            ReplyMode::Early | ReplyMode::EarlyFinal => {
                self.post(extended(Signal::Early));
                if self.config.replies == ReplyMode::Early {
                    req.poll(cx, self.config.protocol);
                } else {
                    self.post(extended(Signal::Complete));
                }
            }
            ReplyMode::Wake(early_us) => {
                self.post(Reply {
                    early_us,
                    ..extended(Signal::Wake)
                });
                self.post(response);
            }
            ReplyMode::Poll
                if self.config.protocol == Protocol::Mainline
                    && status == 0
                    && msg.context.domain() == Ok(Domain::User)
                    && msg.handle > 20 =>
            {
                req.poll(cx, self.config.protocol);
            }
            _ => self.post(response),
        }
    }
    /// Consume a host packet in the simulator, performing remote DMA before
    /// queueing the response. Can be used behind a separate GLINK model.
    pub fn send(&mut self, cx: &mut Ctx, raw: &[u8]) -> Result<bool, Kind> {
        self.send_with(cx, raw, |request, bus| {
            request.echo(bus);
            Ok(())
        })
    }
    /// Delegate one authenticated application method to a simulated
    /// service. Process and utility calls always use the standard model.
    pub fn send_with(
        &mut self,
        cx: &mut Ctx,
        raw: &[u8],
        apply: impl FnOnce(&Request, &mut Ctx) -> Result<(), i32>,
    ) -> Result<bool, Kind> {
        self.access()?;
        if self.config.busy != 0 {
            self.config.busy -= 1;
            return Ok(false);
        }
        if self.config.protocol == Protocol::Modern
            && let Ok(raw) = <[u8; 8]>::try_from(raw)
        {
            let v = u64::from_le_bytes(raw);
            self.signals.push(((v >> 32) as u32, v as u32));
            return Ok(true);
        }
        let msg = Invocation::parse(self.config.protocol, raw).map_err(|_| Kind::Invalid)?;
        let request = Request::decode(cx, msg, self.config)?;
        let fault = self.fault.take();
        let result = if let Some(Fault::Reject(status)) = fault {
            Err(status)
        } else {
            self.execute(cx, &request, fault, apply)
        };
        let status = result.err().unwrap_or(0);
        request.finish(cx, self, fault);
        self.reply(cx, &request, fault, status);
        self.history.push(request);
        self.delay = self.config.latency;
        Ok(true)
    }
    /// Consume a response, preserving it when the receiver is too short.
    pub fn receive(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.access()?;
        if self.delay != 0 {
            self.delay -= 1;
            return Ok(None);
        }
        let Some(msg) = self.queue.front() else {
            return Ok(None);
        };
        let n = msg.len();
        dst.get_mut(..n).ok_or(Kind::Invalid)?.copy_from_slice(msg);
        self.queue.pop_front();
        self.delay = self.config.latency;
        Ok(Some(n))
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, _: usize, width: Width) -> u64 {
        width.mask()
    }
    fn mmio_write(&mut self, _: &mut Ctx, _: usize, _: Width, _: u64) {}
    fn irq_asserted(&self) -> bool {
        self.present.is_present() && !self.queue.is_empty() && self.delay == 0
    }
}
/// Packet endpoint borrowing a simulated peer.
pub struct Port<'a>(pub &'a Sim<Model>);
impl Packet for Port<'_> {
    type Error = Kind;
    fn try_send(&mut self, data: &[u8]) -> Result<bool, Kind> {
        self.0.with_device(|m, cx| m.send(cx, data))
    }
    fn try_recv(&mut self, dst: &mut [u8]) -> Result<Option<usize>, Kind> {
        self.0.with_device(|m, _| m.receive(dst))
    }
}

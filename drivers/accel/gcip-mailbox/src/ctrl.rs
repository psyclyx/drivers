//! Register programming, lifecycle and queue ownership.
use crate::{
    Config, Error, Fault, Invalid, Layout, Pending, Port, Result, Ticket, Unsupported,
    regs::{callisto as d, rio as t},
};
use gcip::{image::Target, kci};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Reg, Segment, lifecycle::enter};

/// State of one mailbox independent of processor power and client state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Constructed without hardware access.
    Attached,
    /// Programming descriptor and cursors.
    Starting,
    /// Mailbox enabled.
    Running,
    /// Descriptor inactive and queue traffic disabled.
    Stopped,
    /// Hardware or protocol fault. Shut down the processor before resetting.
    Failed,
    /// No further register accesses permitted.
    Gone,
}
hw::staged! {State{Attached=>Attached,Starting=>Configured,Running=>Running,Stopped=>Stopped,Failed=>Failed,Gone=>Failed,}}

/// A serialized MMIO owner. `N` bounds the number of simultaneous client
/// commands. KCI and dedicated IIF instances only need the default N=1.
pub struct Controller<M, D, const N: usize = 1> {
    pub(crate) regs: M,
    pub(crate) dma: D,
    pub(crate) cfg: Config,
    pub(crate) layout: Layout,
    mapping: Segment,
    state: State,
    last: Option<Error>,
    pub(crate) tx_tail: u32,
    pub(crate) rx_head: u32,
    pub(crate) seen_head: u32,
    pub(crate) seen_tail: u32,
    pub(crate) counter: u64,
    pub(crate) clients: [Option<Ticket>; N],
    pub(crate) active: Option<Pending>,
    pub(crate) reverse: Option<kci::Response>,
    pub(crate) ack: Option<kci::Response>,
    pub(crate) output: Option<kci::Opcode>,
    pub(crate) auxiliary: u32,
}

#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
#[inline]
pub(crate) fn verify(m: &impl Mmio, r: Reg<u32>, value: u32) -> Result<()> {
    let v = read(m, r)?;
    if value != v {
        return Err(Fault::Readback(v).into());
    }
    Ok(())
}
#[inline]
pub(crate) fn can_start(s: State) -> Result<()> {
    match s {
        State::Attached | State::Stopped => Ok(()),
        State::Gone => Err(Error::Gone),
        _ => Err(Invalid::State.into()),
    }
}
#[inline]
pub(crate) fn available(s: State) -> Result<()> {
    match s {
        State::Running => Ok(()),
        State::Gone => Err(Error::Gone),
        _ => Err(Invalid::State.into()),
    }
}
pub(crate) fn failed<H: Diag + ?Sized>(h: &H, s: &mut State, e: Error) -> Error {
    enter(
        h,
        s,
        if e == Error::Gone {
            State::Gone
        } else {
            State::Failed
        },
    );
    e
}

/// linux: edgetpu_mailbox_reset, edgetpu_mailbox_set_queue,
/// edgetpu_mailbox_init_doorbells. Both parties must be quiescent.
pub(crate) fn rio_configure<H: Barrier + ?Sized>(
    h: &H,
    m: &impl Mmio,
    command: (u64, u32),
    response: (u64, u32),
    version: u32,
    priority: u32,
    automatic: bool,
) -> Result<()> {
    read(m, t::ENABLE)?;
    m.write(t::ENABLE, 0);
    verify(m, t::ENABLE, 0)?;
    m.write(t::COMMAND_ENABLE, 0);
    m.write(t::RESPONSE_ENABLE, 0);
    m.write(t::RESPONSE_CLEAR, 1);
    m.write(t::COMMAND_CLEAR, 1);
    m.write(t::VERSION, version);
    m.write(t::BOOT, 0);
    m.write(t::SPARE, 0);
    m.write(t::SPARE.at(1, 4), 0);
    m.write(t::PRIORITY, priority);
    m.write(t::COMMAND_AUTO, u32::from(automatic));
    m.write(t::COMMAND_LOW, command.0 as u32);
    m.write(t::COMMAND_HIGH, (command.0 >> 32) as u32);
    m.write(t::COMMAND_SIZE, command.1);
    m.write(t::COMMAND_TAIL, 0);
    m.write(t::COMMAND_HEAD, 0);
    m.write(t::RESPONSE_LOW, response.0 as u32);
    m.write(t::RESPONSE_HIGH, (response.0 >> 32) as u32);
    m.write(t::RESPONSE_SIZE, response.1);
    m.write(t::RESPONSE_HEAD, 0);
    m.write(t::RESPONSE_TAIL, 0);
    verify(m, t::COMMAND_SIZE, command.1)?;
    verify(m, t::RESPONSE_SIZE, response.1)?;
    m.write(t::COMMAND_ENABLE, 1);
    m.write(t::RESPONSE_ENABLE, 1);
    h.fence(Fence::DmaWrite);
    m.write(t::ENABLE, 1);
    verify(m, t::ENABLE, 1)
}
pub(crate) fn rio_disable(m: &impl Mmio) -> Result<()> {
    read(m, t::ENABLE)?;
    m.write(t::ENABLE, 0);
    verify(m, t::ENABLE, 0)?;
    m.write(t::COMMAND_ENABLE, 0);
    m.write(t::RESPONSE_ENABLE, 0);
    m.write(t::COMMAND_CLEAR, 1);
    m.write(t::RESPONSE_CLEAR, 1);
    m.write(t::COMMAND_SIZE, 0);
    m.write(t::RESPONSE_SIZE, 0);
    m.write(t::COMMAND_LOW, 0);
    m.write(t::COMMAND_HIGH, 0);
    m.write(t::RESPONSE_LOW, 0);
    m.write(t::RESPONSE_HIGH, 0);
    verify(m, t::ENABLE, 0)
}

impl<M: Mmio, D: DmaBuffer, const N: usize> Controller<M, D, N> {
    /// Validate all geometry, capacities, address widths and alignment.
    /// No memory modification or register access occurs here.
    pub fn new(regs: M, dma: D, cfg: Config) -> Result<Self> {
        let layout = cfg.layout(N)?;
        let mapping = layout.check(dma.bus_addr(), dma.len())?;
        Ok(Self {
            regs,
            dma,
            cfg,
            layout,
            mapping,
            state: State::Attached,
            last: None,
            tx_tail: 0,
            rx_head: 0,
            seen_head: 0,
            seen_tail: 0,
            counter: 0,
            clients: [None; N],
            active: None,
            reverse: None,
            ack: None,
            output: None,
            auxiliary: 0,
        })
    }
    /// Immutable transport configuration.
    pub const fn config(&self) -> Config {
        self.cfg
    }
    /// Checked DMA layout.
    pub const fn layout(&self) -> Layout {
        self.layout
    }
    /// Device-visible arena excluding any spare bytes.
    pub const fn mapping(&self) -> Segment {
        self.mapping
    }
    /// Current lifecycle.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Most recent terminal failure.
    pub const fn last_error(&self) -> Option<Error> {
        self.last
    }
    /// Outstanding user requests, including publication attempts whose
    /// doorbell readback failed. A higher layer can preserve ownership
    /// of command-associated mappings and fences until processor reset.
    #[inline]
    pub fn tickets(&self) -> impl Iterator<Item = Ticket> + '_ {
        self.clients.iter().copied().flatten()
    }
    /// Number of submitted client requests whose results remain unconsumed.
    #[inline]
    pub fn outstanding(&self) -> usize {
        self.clients.iter().flatten().count()
    }
    /// Whether a client command still owns its slot and related mappings.
    #[inline]
    pub fn owns(&self, ticket: Ticket) -> bool {
        self.clients.get(ticket.slot()).copied().flatten() == Some(ticket)
    }
    /// Number of client slots held by this firmware client.
    #[inline]
    pub fn credits_used(&self, client: u32) -> usize {
        self.clients
            .iter()
            .flatten()
            .filter(|t| t.client() == client)
            .count()
    }
    /// Reclaim the mapping. The caller must have quiesced DMA or must
    /// keep the returned memory pinned independently until safe.
    pub fn into_buffer(self) -> D {
        self.dma
    }

    #[inline]
    pub(crate) fn running(&self) -> Result<()> {
        available(self.state)
    }
    #[inline]
    pub(crate) fn fail<H: Diag + ?Sized>(&mut self, h: &H, e: Error) -> Error {
        self.last = Some(e);
        failed(h, &mut self.state, e)
    }
    fn clear(&mut self) {
        self.tx_tail = 0;
        self.rx_head = 0;
        self.seen_head = 0;
        self.seen_tail = 0;
        self.clients.fill(None);
        self.active = None;
        self.reverse = None;
        self.ack = None;
        self.output = None;
        self.auxiliary = 0;
    }
    /// Configure both queues before the peer starts. The controller
    /// owns the shared arena exclusively across this operation.
    pub fn start<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        can_start(self.state)?;
        enter(h, &mut self.state, State::Starting);
        self.clear();
        self.last = None;
        self.initialize(h).map_err(|e| self.fail(h, e))?;
        enter(h, &mut self.state, State::Running);
        Ok(())
    }
    fn initialize<H: Barrier + ?Sized>(&mut self, h: &H) -> Result<()> {
        let base = self.mapping.addr.0;
        let tx = self.layout.command;
        let rx = self.layout.response;
        let tx_addr = base + tx.offset as u64;
        let rx_addr = rx.map_or(0, |q| base + q.offset as u64);
        let count = rx.map_or(0, crate::Queue::entries);
        let dsp = self.cfg.port.target() == Target::Dsp;
        self.dma.zero(0, self.layout.bytes());
        if dsp {
            // linux: gxp_mailbox_descriptor and gxp_mailbox_reinit.
            self.dma.write_u64_le(0, tx_addr);
            self.dma.write_u64_le(8, rx_addr);
            self.dma.write_u32_le(16, tx.entries());
            self.dma.write_u32_le(20, count);
        }
        self.dma.sync_for_device(0, self.layout.bytes());
        h.fence(Fence::DmaWrite);
        let m = &self.regs;
        if dsp {
            read(m, d::STATUS)?;
            m.write(d::DESCRIPTOR, base as u32);
            m.write(d::DEVICE, 0);
            m.write(d::HOST, 0);
            let status = read(m, d::INTMSR1)?;
            if status != 0 {
                m.write(d::INTCR1, status);
            }
            verify(m, d::DESCRIPTOR, base as u32)?;
            h.fence(Fence::DmaWrite);
            m.write(d::STATUS, 1);
            verify(m, d::STATUS, 1)
        } else {
            rio_configure(
                h,
                m,
                (tx_addr, tx.entries()),
                (rx_addr, count),
                self.cfg.version,
                0,
                false,
            )
        }
    }
    /// Inspect Rio's diagnostic firmware boot stage on the KCI mailbox.
    pub fn boot_stage(&self) -> Result<u32> {
        self.running()?;
        if self.cfg.port != Port::TpuKci {
            return Err(Unsupported::Port.into());
        }
        read(&self.regs, t::BOOT)
    }
    /// Disable a drained mailbox with both parties quiescent.
    pub fn stop<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        self.running()?;
        if self.outstanding() != 0
            || self.active.is_some()
            || self.reverse.is_some()
            || self.ack.is_some()
        {
            return Err(Invalid::Busy.into());
        }
        if self.free(h)? != self.layout.command.entries() {
            return Err(Invalid::Busy.into());
        }
        self.stop_after_reset(h)
    }
    /// Disable after a peer reset or authenticated processor shutdown.
    /// This invalidates unconsumed tickets. Do not call it while the
    /// processor could still issue DMA transactions.
    pub fn stop_after_reset<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        match self.state {
            State::Gone => return Err(Error::Gone),
            State::Attached | State::Stopped => return Ok(()),
            _ => {}
        }
        let result = match self.cfg.port.target() {
            Target::Dsp => self.dsp_disable(),
            Target::Tpu => rio_disable(&self.regs),
        };
        result.map_err(|e| self.fail(h, e))?;
        self.quiesced(h);
        Ok(())
    }
    fn dsp_disable(&self) -> Result<()> {
        read(&self.regs, d::STATUS)?;
        self.regs.write(d::STATUS, 0);
        self.regs.write(d::RESET, 1);
        verify(&self.regs, d::STATUS, 0)
    }
    /// Forget outstanding transactions after an external reset which
    /// already disabled the mailbox and quiesced DMA. No MMIO is used.
    /// Removal remains terminal.
    pub fn quiesced<H: Barrier + Diag + ?Sized>(&mut self, h: &H) {
        h.fence(Fence::Full);
        self.clear();
        if self.state != State::Gone {
            enter(h, &mut self.state, State::Stopped);
        }
    }
}

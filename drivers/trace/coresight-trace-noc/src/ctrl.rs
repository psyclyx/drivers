//! Open the link for its first user and close it after the last.
use crate::{
    Invalid, Packets, Result, Unsupported, Variant,
    error::access,
    regs::{CTRL, FLUSH_DONE, FLUSH_REQUEST, FREQVAL, PORT_ENABLE, SYNC, SYNCR, WINDOW, XLD},
};
use coresight::{Ports, checked, read};
use hw::{AmbaId, Diag, Mmio, lifecycle::enter};

/// Bus identity and mask. linux: trace_noc_ids.
pub const IDENTITY: (u32, u32) = (0x000f_0c00, 0x000f_ff00);

/// Whether the link passes trace.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// No users.
    Closed,
    /// At least one user.
    Open,
    /// An access failed. The link may be open or closed.
    Failed,
}
hw::staged! {
    State {
        Closed => Attached,
        Open => Running,
        Failed => Failed,
    }
}

/// One trace NoC with up to 32 inputs.
pub struct Controller<M> {
    m: M,
    variant: Variant,
    routes: Ports<32>,
    state: State,
}
impl<M: Mmio> Controller<M> {
    /// Bind a window of `bytes`. `inputs` is the mask of connected ports.
    /// No I/O.
    pub fn new(m: M, bytes: usize, variant: Variant, inputs: u32) -> Result<Self> {
        if bytes < WINDOW {
            return Err(Invalid::Window.into());
        }
        Ok(Self {
            m,
            variant,
            routes: Ports::new(inputs).map_err(Invalid::from)?,
            state: State::Closed,
        })
    }
    /// Current state.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Users per input.
    pub const fn routes(&self) -> &Ports<32> {
        &self.routes
    }
    /// Check the identity. Pass `arm,primecell-periphid` if the node has
    /// one, as on the SM8850. Otherwise it is read from the last registers
    /// of the first page, which must be mapped.
    pub fn identify(&self, known: Option<AmbaId>) -> Result<AmbaId> {
        let id = match known {
            Some(id) => id,
            None => AmbaId::identify(&self.m)?,
        };
        if !id.matches(IDENTITY.0, IDENTITY.1) {
            return Err(Unsupported::Identity.into());
        }
        Ok(id)
    }
    /// Add a user of an input. The first one opens the link for all inputs.
    /// The component must be on and the sink ready.
    /// linux: trace_noc_enable, interconnect_trace_noc_enable.
    pub fn acquire(&mut self, h: &(impl Diag + ?Sized), port: u8) -> Result<()> {
        if self.state == State::Failed {
            return Err(Invalid::State.into());
        }
        let mut next = self.routes;
        next.acquire(port).map_err(Invalid::from)?;
        if self.state == State::Closed {
            let opened = self.open();
            self.settle(h, opened, State::Open)?;
        }
        self.routes = next;
        Ok(())
    }
    /// Remove a user of an input. The last one closes the link, which must
    /// happen after its source has stopped.
    /// linux: trace_noc_disable, interconnect_trace_noc_disable.
    pub fn release(&mut self, h: &(impl Diag + ?Sized), port: u8) -> Result<()> {
        if self.state == State::Failed {
            return Err(Invalid::State.into());
        }
        let mut next = self.routes;
        next.release(port).map_err(Invalid::from)?;
        if next.enabled() == 0 {
            let closed = self.close();
            self.settle(h, closed, State::Closed)?;
        }
        self.routes = next;
        Ok(())
    }
    /// Bring the registers in line with the users, after a failure or
    /// when the component has lost power.
    pub fn recover(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let (r, state) = if self.routes.enabled() == 0 {
            (self.close(), State::Closed)
        } else {
            (self.open(), State::Open)
        };
        self.settle(h, r, state)
    }
    /// Close the link and forget all users.
    pub fn stop(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        let closed = self.close();
        self.settle(h, closed, State::Closed)?;
        self.routes = Ports::new(self.routes.allowed()).map_err(Invalid::from)?;
        Ok(())
    }
    /// Start flushing the trace that is still in the link. See
    /// [`Self::flushed`]. linux: flush_req_store.
    pub fn flush(&mut self) -> Result<()> {
        self.request(|_| FLUSH_REQUEST)
    }
    /// Whether the hardware reports a completed flush. Nothing says how soon
    /// after [`Self::flush`] this drops, so an early `true` may be about the
    /// flush before. linux: flush_status_show.
    pub fn flushed(&self) -> Result<bool> {
        self.packets()?;
        Ok(read(&self.m, CTRL).map_err(access)? & FLUSH_DONE != 0)
    }
    /// Send one frequency packet. linux: freq_ts_req_store.
    pub fn send_frequency(&mut self) -> Result<()> {
        self.request(|p| p.layout.frequency_request())
    }
    /// The packet settings of an open aggregator.
    fn packets(&self) -> Result<Packets> {
        let Variant::Aggregator(p) = self.variant else {
            return Err(Unsupported::Packets.into());
        };
        if self.state != State::Open {
            return Err(Invalid::State.into());
        }
        Ok(p)
    }
    fn request(&self, bit: impl Fn(&Packets) -> u32) -> Result<()> {
        let p = self.packets()?;
        let old = read(&self.m, CTRL).map_err(access)?;
        self.m.write(CTRL, p.idle(old) | bit(&p));
        Ok(())
    }
    fn open(&self) -> Result<()> {
        let m = &self.m;
        if let Variant::Aggregator(p) = &self.variant {
            m.write(XLD, u32::from(p.id.get()));
            m.write(SYNCR, SYNC);
            if let Some(f) = p.frequency {
                m.write(FREQVAL, f.get());
            }
        }
        let old = read(m, CTRL).map_err(access)?;
        let (new, stable) = match &self.variant {
            Variant::Interconnect => (old | PORT_ENABLE, PORT_ENABLE),
            Variant::Aggregator(p) => (p.control(old), p.stable()),
        };
        checked(m, CTRL, new, stable).map_err(access)
    }
    fn close(&self) -> Result<()> {
        checked(&self.m, CTRL, 0, PORT_ENABLE).map_err(access)
    }
    fn settle(&mut self, h: &(impl Diag + ?Sized), r: Result<()>, done: State) -> Result<()> {
        let next = if r.is_ok() { done } else { State::Failed };
        if next != self.state {
            enter(h, &mut self.state, next);
        }
        r
    }
}

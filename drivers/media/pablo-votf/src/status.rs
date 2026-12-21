//! Service observations and connection repair. Linux
//! `votfitf_check_wait_con` and `votfitf_check_invalid_state`.
use crate::{
    Controller, Endpoint, Result, Route, Unsupported,
    ctrl::{read, set},
    regs::{self as r, agent_rx as ar, agent_tx as at, rx, tx},
    wire::Channel,
};
use hw::{Diag, Mmio};

/// One live service diagnostic snapshot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Observation {
    /// Transfer pending.
    pub busy: bool,
    /// Writer credit or agent byte occupancy, absent on a server reader.
    pub fullness: Option<u32>,
    /// Sticky lost connection signal, only present on server readers.
    pub lost: bool,
    /// C2SERV debug output, absent on C2AGENT.
    pub debug: Option<u16>,
}

impl Observation {
    /// Low four debug bits. The other status bits vary by revision.
    #[must_use]
    pub const fn phase(self) -> Option<u8> {
        match self.debug {
            Some(raw) => Some((raw & 15) as u8),
            None => None,
        }
    }
    /// A service reporting idle while still busy should be flushed.
    #[must_use]
    pub const fn needs_flush(self) -> bool {
        self.busy && matches!(self.phase(), Some(0))
    }
}
/// Selected status of both local endpoints.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Status {
    /// Writer status, absent for an external source.
    pub writer: Option<Observation>,
    /// Reader status, absent for an external sink.
    pub reader: Option<Observation>,
}

impl Status {
    /// Both server state machines are waiting for the initial connection.
    #[must_use]
    pub fn waiting(self) -> bool {
        self.writer.and_then(Observation::phase) == Some(2)
            && self.reader.and_then(Observation::phase) == Some(1)
    }
    /// An endpoint is waiting for a token or reset acknowledgement.
    #[must_use]
    pub fn awaiting_ack(self) -> bool {
        self.writer.and_then(Observation::phase) == Some(5)
            || self.reader.and_then(Observation::phase) == Some(7)
    }
}
impl<M: Mmio, const N: usize> Controller<M, N> {
    fn observe(&self, ch: Channel, e: Endpoint, writer: bool) -> Result<Observation> {
        self.online(ch.index)?;
        let m = &self.maps[ch.index];
        let agent = self.cfg.nodes[ch.index].module.agent();
        let get = |reg| read(m, ch.port.reg(reg));
        let debug = if agent {
            None
        } else {
            set(m, r::DEBUG, e.selector(!writer))?;
            Some(read(m, r::STATE)? as u16)
        };
        let fullness = match (agent, writer) {
            (false, true) => Some(get(tx::FULL)?),
            (false, false) => None,
            (true, true) => Some(get(at::FULL)?),
            (true, false) => Some(get(ar::FULL)?),
        };
        let lost = !agent && !writer && get(rx::LOST)? & 1 != 0;
        let busy = read(m, self.busy(ch, writer))? & 1 != 0;
        Ok(Observation {
            busy,
            fullness,
            lost,
            debug,
        })
    }
    /// Read each local endpoint, selecting its diagnostic page.
    #[inline]
    pub fn status<H: Diag + ?Sized>(&mut self, h: &H, route: Route) -> Result<Status> {
        self.running()?;
        let sides = self.claims(route)?;
        let writer = sides
            .writer
            .map(|p| self.observe(p, route.source, true))
            .transpose()
            .map_err(|e| self.fail(h, e))?;
        let reader = sides
            .reader
            .map(|p| self.observe(p, route.destination, false))
            .transpose()
            .map_err(|e| self.fail(h, e))?;
        Ok(Status { writer, reader })
    }
    /// Break a mutual wait using a rejection token. Works only for two
    /// local C2SERV services. Returns whether a packet was sent.
    pub fn reject_waiting<H: Diag + ?Sized>(&mut self, h: &H, route: Route) -> Result<bool> {
        self.running()?;
        let channels = self.claims(route)?;
        let (Some(src), Some(dst)) = (channels.writer, channels.reader) else {
            return Err(Unsupported::Module.into());
        };
        if self.cfg.nodes[src.index].module.agent() || self.cfg.nodes[dst.index].module.agent() {
            return Err(Unsupported::Module.into());
        }
        if !self.status(h, route)?.waiting() {
            return Ok(false);
        }
        self.maps[src.index].write(r::PACKET, route.rejection()?);
        self.online(src.index).map_err(|e| self.fail(h, e))?;
        Ok(true)
    }
}

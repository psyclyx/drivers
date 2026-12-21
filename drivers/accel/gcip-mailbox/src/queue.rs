//! Ordered producer and consumer paths, host-assigned client identities.
use crate::{
    Controller, Fault, Invalid, Port, Result, Unsupported, Wait,
    ctrl::{read, verify},
    irq,
    regs::{callisto as d, rio as t},
};
use gcip::{extra::Additional, image::Target, kci, uci, vii};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, Mmio, Segment, wait};

/// Host identity of a live client request. Slot indices can be reused
/// once the matching completion is consumed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket {
    client: u32,
    sequence: u64,
    slot: u16,
}
impl Ticket {
    /// Per-processor firmware client identifier.
    pub const fn client(self) -> u32 {
        self.client
    }
    /// Host-generated command sequence.
    pub const fn sequence(self) -> u64 {
        self.sequence
    }
    /// Client storage slot, stable until response or reset.
    pub const fn slot(self) -> usize {
        self.slot as usize
    }
}

/// One consumed result or pending reverse request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// KCI completion, including firmware failures.
    Control(kci::Response),
    /// Firmware-originated KCI request. Process it and then call
    /// [Controller::complete_reverse] before draining further.
    Reverse(kci::Response),
    /// Client response and released supplementary object slot.
    Uci(Ticket, uci::Response),
    /// Client result from the TPU.
    Vii(Ticket, vii::Response),
}

impl<M: Mmio, D: DmaBuffer, const N: usize> Controller<M, D, N> {
    /// Inspect command queue capacity. This is independent of host
    /// limits on simultaneously outstanding client requests.
    #[inline]
    pub fn free<H: Diag + ?Sized>(&mut self, h: &H) -> Result<u32> {
        self.running()?;
        self.command_progress().map_err(|e| self.fail(h, e))
    }
    #[inline]
    fn command_progress(&mut self) -> Result<u32> {
        let head = match self.cfg.port.target() {
            Target::Dsp => read(&self.regs, d::DEVICE)? >> 16,
            Target::Tpu => read(&self.regs, t::COMMAND_HEAD)?,
        };
        let r = self.layout.command.ring;
        let queued = r
            .count(self.seen_head, self.tx_tail)
            .map_err(|_| Fault::Ring)?;
        let consumed = r.count(self.seen_head, head).map_err(|_| Fault::Ring)?;
        if consumed > queued {
            return Err(Fault::Ring.into());
        }
        self.seen_head = head;
        Ok(r.entries() - queued + consumed)
    }
    #[inline]
    fn responses(&mut self) -> Result<u32> {
        let tail = match self.cfg.port.target() {
            Target::Dsp => read(&self.regs, d::DEVICE)? & 0xffff,
            Target::Tpu => read(&self.regs, t::RESPONSE_TAIL)?,
        };
        let r = self.layout.response.ok_or(Unsupported::Port)?.ring;
        let available = r
            .count(self.rx_head, self.seen_tail)
            .map_err(|_| Fault::Ring)?;
        let added = r.count(self.seen_tail, tail).map_err(|_| Fault::Ring)?;
        if added > r.entries() - available {
            return Err(Fault::Ring.into());
        }
        self.seen_tail = tail;
        Ok(available + added)
    }
    #[inline]
    pub(crate) fn next(&self) -> Result<u64> {
        let limit = match self.cfg.port {
            Port::DspKci | Port::TpuKci => kci::REVERSE - 1,
            Port::Uci => u64::from(u32::MAX),
            Port::Iif | Port::Vii => u64::MAX,
        };
        if self.counter >= limit {
            return Err(Invalid::Exhausted.into());
        }
        Ok(self.counter + 1)
    }
    #[inline]
    fn ticket(&self, client: u32) -> Result<Ticket> {
        self.running()?;
        let slot = self
            .clients
            .iter()
            .position(Option::is_none)
            .ok_or(Invalid::Credit)?;
        Ok(Ticket {
            client,
            sequence: self.next()?,
            slot: slot as u16,
        })
    }
    #[inline]
    pub(crate) fn room<H: Diag + ?Sized>(&mut self, h: &H) -> Result<()> {
        if self.free(h)? == 0 {
            return Err(Invalid::Full.into());
        }
        Ok(())
    }

    /// Queue a DSP runtime command. Additional information is copied to
    /// the reserved slot, retained through out-of-order responses.
    #[inline]
    pub fn submit_uci<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: u32,
        command: uci::Command,
        extra: Option<Additional<'_>>,
    ) -> Result<Ticket> {
        if self.cfg.port != Port::Uci {
            return Err(Unsupported::Port.into());
        }
        let ticket = self.ticket(client)?;
        let offset = self.layout.workspace + self.layout.stride * ticket.slot();
        let extra_len = extra
            .map(|a| a.layout().map(gcip::extra::Layout::bytes))
            .transpose()
            .map_err(Invalid::Command)?;
        if extra_len.is_some_and(|n| n > self.cfg.extra) {
            return Err(Invalid::Space.into());
        }
        let segment = extra_len.map(|n| Segment::new(self.dma.bus_addr_at(offset), u32::from(n)));
        let raw = command
            .encode(ticket.sequence as u32, client, segment)
            .map_err(Invalid::Command)?;
        self.room(h)?;
        if let Some(a) = extra {
            let n = a
                .emit(usize::from(self.cfg.extra), |pos, bytes| {
                    self.dma.write_bytes(offset + pos, bytes);
                })
                .map_err(Invalid::Command)?;
            self.dma.sync_for_device(offset, usize::from(n));
        }
        self.submit(h, ticket, &raw)
    }

    /// Queue a standard VII command. The caller controls client grants,
    /// per-client credits, coherency and lifetime of the referenced data.
    #[inline]
    pub fn submit_vii<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        client: u32,
        command: vii::Command,
    ) -> Result<Ticket> {
        if self.cfg.port != Port::Vii {
            return Err(Unsupported::Port.into());
        }
        let ticket = self.ticket(client)?;
        let raw = command
            .encode(ticket.sequence, client)
            .map_err(Invalid::Command)?;
        self.room(h)?;
        self.submit(h, ticket, &raw)
    }

    #[inline]
    fn submit<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        ticket: Ticket,
        packet: &[u8],
    ) -> Result<Ticket> {
        self.counter = ticket.sequence;
        self.clients[ticket.slot()] = Some(ticket);
        self.publish(h, packet)?;
        Ok(ticket)
    }

    /// Notify the DSP of a signalled inter-IP fence without expecting
    /// a response. A dedicated IIF port does not allocate sequences.
    #[inline]
    pub fn unblock<H: Barrier + Diag + ?Sized>(&mut self, h: &H, id: u16) -> Result<()> {
        self.running()?;
        let sequence = match self.cfg.port {
            Port::Uci => self.next()?,
            Port::Iif => 0,
            _ => return Err(Unsupported::Port.into()),
        };
        self.room(h)?;
        self.counter = sequence;
        self.publish(h, &uci::unblock(sequence as u32, id))
    }

    /// All validation, including room and software ownership, precedes
    /// this call. Doorbell failure leaves leases intact for reset.
    #[inline]
    pub(crate) fn publish<H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        packet: &[u8],
    ) -> Result<()> {
        let q = self.layout.command;
        debug_assert_eq!(q.stride, packet.len());
        let pos = q.slot(self.tx_tail);
        self.tx_tail = q
            .ring
            .advance(self.tx_tail, 1)
            .map_err(|_| self.fail(h, Fault::Ring.into()))?;
        self.dma.write_bytes(pos, packet);
        self.dma.sync_for_device(pos, packet.len());
        h.fence(Fence::DmaWrite);
        let (reg, val) = match self.cfg.port.target() {
            Target::Dsp => (d::HOST, (self.tx_tail << 16) | self.rx_head),
            Target::Tpu => (t::COMMAND_TAIL, self.tx_tail),
        };
        self.regs.write(reg, val);
        self.kick(h);
        verify(&self.regs, reg, val).map_err(|e| self.fail(h, e))
    }
    #[inline]
    fn kick<H: Barrier + ?Sized>(&self, h: &H) {
        let reg = match self.cfg.port.target() {
            Target::Dsp => d::INTGR0,
            Target::Tpu => t::KICK,
        };
        h.fence(Fence::DmaWrite);
        self.regs.write(reg, 1);
    }
    #[inline]
    fn response_bytes<const S: usize>(&self, pos: usize) -> [u8; S] {
        self.dma.sync_for_cpu(pos, S);
        let mut bytes = [0; S];
        self.dma.read_bytes(pos, &mut bytes);
        bytes
    }
    #[inline]
    fn retire(&mut self, client: u32, sequence: u64) -> Result<Ticket> {
        let cell = self
            .clients
            .iter_mut()
            .find(|q| q.is_some_and(|x| x.client == client && x.sequence == sequence))
            .ok_or(Fault::Response)?;
        cell.take().ok_or_else(|| Fault::Response.into())
    }
    #[inline]
    fn receive<H: Barrier + ?Sized>(
        &mut self,
        h: &H,
        q: crate::Queue,
        available: u32,
    ) -> Result<Event> {
        let pos = q.slot(self.rx_head);
        h.fence(Fence::DmaRead);
        let event = match self.cfg.port {
            Port::DspKci | Port::TpuKci => {
                let r = kci::Response::parse(&self.response_bytes(pos));
                self.control_event(r)?
            }
            Port::Uci => {
                let r = uci::Response::parse(&self.response_bytes(pos));
                Event::Uci(self.retire(r.client, r.sequence)?, r)
            }
            Port::Vii => {
                let r = vii::Response::parse(&self.response_bytes(pos));
                Event::Vii(self.retire(r.client, r.sequence)?, r)
            }
            Port::Iif => return Err(Unsupported::Port.into()),
        };
        self.rx_head = q.ring.advance(self.rx_head, 1).map_err(|_| Fault::Ring)?;
        let (reg, value) = match self.cfg.port.target() {
            Target::Dsp => (d::HOST, (self.tx_tail << 16) | self.rx_head),
            Target::Tpu => (t::RESPONSE_HEAD, self.rx_head),
        };
        h.fence(Fence::Full);
        self.regs.write(reg, value);
        // linux: gcip_kci_after_fetch_resps, gxp_mailbox_ops_after_fetch_resps,
        // edgetpu_ikv_after_fetch_resps. A single-entry drain releases
        // space immediately when the observed backlog crosses this mark.
        let threshold = if self.cfg.port == Port::Uci {
            q.entries()
        } else {
            q.entries() / 2
        };
        if available >= threshold {
            self.kick(h);
        }
        Ok(event)
    }
    /// Nonblocking drain after separate top-half handling. A returned
    /// reverse request remains current until explicitly handled.
    #[inline]
    pub fn drain<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Event>> {
        self.running()?;
        let q = self.layout.response.ok_or(Unsupported::Port)?;
        if let Some(r) = self.reverse {
            return Ok(Some(Event::Reverse(r)));
        }
        if !self.flush_ack(h)? {
            return Ok(None);
        }
        let available = self.responses().map_err(|e| self.fail(h, e))?;
        if available == 0 {
            return Ok(None);
        }
        self.receive(h, q, available)
            .map(Some)
            .map_err(|e| self.fail(h, e))
    }
    /// Check interrupt sources and inspect queue state even when a
    /// previous edge coalesced or was lost.
    #[inline]
    pub fn poll<H: Barrier + Diag + ?Sized>(&mut self, h: &H) -> Result<Option<Event>> {
        self.running()?;
        if !self.cfg.port.duplex() {
            return Err(Unsupported::Port.into());
        }
        if let Some(irq) =
            irq::take(&self.regs, self.cfg.port.target()).map_err(|e| self.fail(h, e))?
        {
            self.on_irq(irq)?;
        }
        self.drain(h)
    }
    /// Bounded wait for any response. Timeouts retain ownership.
    pub async fn wait<H: Hal + ?Sized>(&mut self, h: &H) -> Result<Event> {
        wait::until(h, Wait::Response, self.cfg.timeouts.response, || {
            self.poll(h).transpose()
        })
        .await?
    }
}

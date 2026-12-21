//! Validate completion ownership before advancing a queue.
//! linux: `dhd_msgbuf.c` dhd_prot_process_ctrlbuf,
//! dhd_prot_process_msgbuf_rxcpl and dhd_prot_process_msgbuf_txcpl.
mod batch;
pub(super) use batch::Pending;

use super::{Buffer, Device, Flow, FlowState, Mailbox, Packet};
use crate::{
    Fault, Invalid, Result, Wait,
    wire::message::{REQUEST_ID, Response, kind},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, Sleep, wait::Paced};

/// Device-to-host rings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Ring {
    /// Flow control, commands, events and mailbox.
    Control = 2,
    /// Transmit completions.
    Transmit = 3,
    /// Received frames.
    Receive = 4,
}

/// One unit of work. Synchronize payloads for CPU access before
/// reading them. Packet cookies are returned exactly once.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Completion {
    /// TX payload may be unmapped.
    Transmit {
        /// Cookie supplied to transmit.
        cookie: u64,
        /// Flow ID.
        flow: u16,
        /// Message status.
        status: i16,
        /// MAC TX status.
        tx_status: u16,
    },
    /// Receive buffer with checked offset and length.
    Receive {
        /// Cookie supplied to post.
        cookie: u64,
        /// Virtual interface.
        interface: u8,
        /// Message status.
        status: i16,
        /// Frame offset in bytes.
        offset: u16,
        /// Frame length in bytes.
        length: u16,
        /// Receive flags.
        flags: u16,
        /// Device RX status.
        rx_status: [u32; 2],
    },
    /// Asynchronous firmware event.
    Event {
        /// Cookie supplied to post.
        cookie: u64,
        /// Virtual interface.
        interface: u8,
        /// Message status.
        status: i16,
        /// Event offset in bytes.
        offset: u16,
        /// Event length in bytes.
        length: u16,
        /// Sequence number for detecting dropped events.
        sequence: u16,
    },
    /// Command input may be unmapped. Await the separate response.
    Ack {
        /// Transaction ID.
        transaction: u16,
        /// Message status.
        status: i16,
    },
    /// Command response buffer may be unmapped.
    Reply {
        /// Cookie supplied to post.
        cookie: u64,
        /// Transaction ID.
        transaction: u16,
        /// Message status.
        status: i16,
        /// Reply size in bytes.
        length: u16,
    },
    /// Completed flow transition.
    Flow {
        /// Flow ID.
        flow: u16,
        /// Message status.
        status: i16,
        /// New state, including rollback on failure.
        state: FlowState,
    },
    /// General or ring-specific device status.
    Status {
        /// Message status.
        status: i16,
        /// Reported ring ID.
        ring: u16,
        /// Producer position if a specific entry is implicated.
        index: Option<u16>,
    },
    /// Mailbox carried by the control ring.
    Mailbox(Mailbox),
}

impl Completion {
    /// Packet framing of a receive completion. Check for radio traffic
    /// before passing data to the Ethernet path.
    pub const fn receive_kind(&self) -> Option<crate::wire::post::Receive> {
        if let Self::Receive { flags, .. } = self {
            Some(crate::wire::post::Receive::decode(*flags))
        } else {
            None
        }
    }
}

/// Nonblocking result for a completion ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Poll {
    /// Producer and consumer positions match.
    Empty,
    /// The device published its index before the entry was visible.
    /// Retry later, or use [`Device::poll_synced`].
    Pending,
    /// One completion consumed.
    Item(Completion),
}

fn bad(r: &Response) -> Fault {
    Fault::Completion {
        kind: r.kind(),
        id: r.id(),
    }
}

impl<M: Mmio, B: DmaBuffer> Device<'_, M, B> {
    /// Consume at most one completion. Unexpected packet classes, stale
    /// transactions and out-of-range lengths leave the entry and all
    /// mappings intact. Stop and recover after a device fault.
    /// Validate all packet records of an aggregate before returning
    /// its first cookie. The ring cursor advances on its final cookie.
    pub fn poll(&mut self, h: &(impl Barrier + ?Sized), ring: Ring) -> Result<Poll> {
        self.poll_ready()?;
        self.check_trap(h)?;
        if let Some(slot) = ring.batch_slot()
            && let Some(batch) = self.batches[slot]
        {
            return self.next_completion(h, ring, batch);
        }
        let id = ring as u16;
        let cursor = self.common[id as usize];
        let setup = self.layout()?;
        let (base, depth, length) = setup.arena.ring(id).ok_or(Invalid::State)?;
        let producer = self.device_index(h, id, true, depth)?;
        if cursor.index == producer {
            return Ok(Poll::Empty);
        }
        let at = base + usize::from(cursor.index) * length;
        let mut response = Response([0; 40]);
        self.dma.sync_for_cpu(at, length);
        self.dma.read_bytes(at, &mut response.0[..length]);
        if !cursor.complete(setup.shared.features, &response.0[..length]) {
            return Ok(Poll::Pending);
        }
        h.fence(Fence::DmaRead);
        let item = match (ring, response.kind()) {
            (Ring::Transmit, kind::TX_BATCH) | (Ring::Receive, kind::RX_BATCH) => {
                return self.aggregate(h, ring, producer, &response);
            }
            (Ring::Transmit, kind::TX_STATUS) => self.tx_done(&response)?,
            (Ring::Receive, kind::RX_DONE) => self.post_done(&response, Buffer::Receive)?,
            (Ring::Control, _) => self.control(&response)?,
            _ => return Err(bad(&response).into()),
        };
        let next = cursor.next(depth);
        self.common[id as usize] = next;
        self.publish(h, id, false, next.index)?;
        Ok(Poll::Item(item))
    }

    /// Poll, waiting only if a device index has advanced ahead of
    /// visible completion bytes. An empty queue returns immediately.
    pub async fn poll_synced(
        &mut self,
        h: &(impl Barrier + Diag + Sleep + ?Sized),
        ring: Ring,
    ) -> Result<Option<Completion>> {
        let mut wait = Paced::start(h, Wait::Sync, self.ctrl.cfg.timeouts.sync);
        loop {
            match self.poll(h, ring)? {
                Poll::Empty => return Ok(wait.ready(None)),
                Poll::Pending => {
                    self.ctrl.presence()?;
                    wait.not_yet_unread().await?;
                }
                Poll::Item(c) => return Ok(wait.ready(Some(c))),
            }
        }
    }

    fn control(&mut self, r: &Response) -> Result<Completion> {
        let status = r.status();
        match r.kind() {
            kind::GENERAL | kind::STATUS => Ok(Completion::Status {
                status,
                ring: r.ring(),
                index: (r.kind() == kind::STATUS).then(|| r.half(12)),
            }),
            4 | 6 | 8 | 22 | 24 => self.flow_done(r),
            kind::ACK => {
                let io = self
                    .ioctl
                    .as_mut()
                    .filter(|io| {
                        !io.acknowledged && r.id() == REQUEST_ID && r.word(12) == io.command.code
                    })
                    .ok_or_else(|| bad(r))?;
                io.acknowledged = true;
                Ok(Completion::Ack {
                    transaction: io.transaction,
                    status,
                })
            }
            kind::REPLY => self.post_done(r, Buffer::Response),
            kind::NOTIFY => self.post_done(r, Buffer::Event),
            kind::D2H_MAILBOX => {
                let message = Mailbox(r.word(12));
                self.received(message)?;
                Ok(Completion::Mailbox(message))
            }
            _ => Err(bad(r).into()),
        }
    }

    fn packet(&self, r: &Response) -> Result<(usize, Packet)> {
        let i = r.id().wrapping_sub(1) as usize;
        Ok((
            i,
            self.slots.get(i).and_then(|s| s.0).ok_or_else(|| bad(r))?,
        ))
    }
    fn tx_packet(&self, r: &Response) -> Result<(usize, u16, u64)> {
        let (i, Packet::Transmit { flow, cookie, .. }) = self.packet(r)? else {
            return Err(bad(r).into());
        };
        if r.ring() != flow {
            return Err(bad(r).into());
        }
        Ok((i, flow, cookie))
    }
    fn tx_done(&mut self, r: &Response) -> Result<Completion> {
        let (i, flow, cookie) = self.tx_packet(r)?;
        let f = &mut self.flows[usize::from(flow - 2)];
        f.inflight = f.inflight.checked_sub(1).ok_or_else(|| bad(r))?;
        if f.inflight == 0 && f.state == FlowState::Draining {
            *f = Flow::EMPTY;
        }
        self.slots[i].0 = None;
        Ok(Completion::Transmit {
            cookie,
            flow,
            status: r.status(),
            tx_status: r.half(14),
        })
    }
    fn inspect_post(&self, r: &Response, expected: Buffer) -> Result<(usize, Completion)> {
        let (
            i,
            Packet::Posted {
                buffer,
                segment,
                cookie,
            },
        ) = self.packet(r)?
        else {
            return Err(bad(r).into());
        };
        if buffer != expected {
            return Err(bad(r).into());
        }
        let (status, interface) = (r.status(), r.interface());
        let check = |offset: u16, length: u16| -> Result<()> {
            if u32::from(offset) + u32::from(length) > segment.len {
                return Err(bad(r).into());
            }
            Ok(())
        };
        let default = self.layout()?.shared.rx_offset;
        let item = match buffer {
            Buffer::Receive => {
                let length = r.half(14);
                let offset = if r.half(16) == 0 { default } else { r.half(16) };
                check(offset, length)?;
                Completion::Receive {
                    cookie,
                    status,
                    interface,
                    length,
                    offset,
                    flags: r.half(18),
                    rx_status: [r.word(20), r.word(24)],
                }
            }
            Buffer::Event => {
                let length = r.half(12);
                check(default, length)?;
                Completion::Event {
                    cookie,
                    status,
                    interface,
                    length,
                    offset: default,
                    sequence: r.half(14),
                }
            }
            Buffer::Response => {
                let length = r.half(12);
                let io = self
                    .ioctl
                    .filter(|io| {
                        io.acknowledged
                            && io.transaction == r.half(14)
                            && io.command.code == r.word(16)
                            && length <= io.command.output
                    })
                    .ok_or_else(|| bad(r))?;
                check(0, length)?;
                Completion::Reply {
                    cookie,
                    status,
                    length,
                    transaction: io.transaction,
                }
            }
        };
        Ok((i, item))
    }
    fn post_done(&mut self, r: &Response, buffer: Buffer) -> Result<Completion> {
        let (i, item) = self.inspect_post(r, buffer)?;
        if buffer == Buffer::Response {
            self.ioctl = None;
        }
        self.counts[buffer as usize] -= 1;
        self.slots[i].0 = None;
        Ok(item)
    }
    fn flow_done(&mut self, r: &Response) -> Result<Completion> {
        use FlowState::{
            Creating, Deleting, Draining, Flushing, Free, Open, Resuming, Suspended, Suspending,
        };
        let flow = r.ring();
        let f = self
            .flows
            .get_mut(usize::from(flow.wrapping_sub(2)))
            .ok_or_else(|| bad(r))?;
        let status = r.status();
        let ok = status == 0;
        let state = match (r.kind(), f.state) {
            (4, Creating) => {
                if ok {
                    Open
                } else {
                    Free
                }
            }
            (6, Deleting) if ok => {
                if f.inflight == 0 {
                    Free
                } else {
                    Draining
                }
            }
            (6, Deleting) | (8, Flushing) => Open,
            (22, Resuming) => {
                if ok {
                    Open
                } else {
                    Suspended
                }
            }
            (24, Suspending) => {
                if ok {
                    Suspended
                } else {
                    Open
                }
            }
            _ => return Err(bad(r).into()),
        };
        if state == Free {
            *f = Flow::EMPTY;
        } else {
            f.state = state;
        }
        Ok(Completion::Flow {
            flow,
            status,
            state,
        })
    }
}

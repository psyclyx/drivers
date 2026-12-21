//! Serialized, credit-limited UCI data.
//!
//! AOSP uwb_core/src/uci/uci_manager.rs, send_data_packet_fragment,
//! retry_uci_data_snd and handle_session_state_notification.
use super::{Client, Incoming, Phase};
use crate::{Controller, Fault, Invalid, Layer, Link, Result, Wait};
use hw::{Diag, Sleep, wait::Paced};
use uci::{
    Assembler, Frame, Frames, Kind, Message, Notice,
    data::Data,
    session::{Flow, State},
};

/// Device limits for a single session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DataOptions {
    /// Device limit from [`uci::session::Version::data_limit`].
    pub packet: u16,
    /// Replays allowed for an explicit CORE_GENERIC_ERROR_NTF with
    /// status UCI_STATUS_COMMAND_RETRY on the most recent fragment.
    pub retries: u8,
}
impl DataOptions {
    /// AOSP fallback and MAX_RETRY_COUNT.
    pub const AOSP: Self = Self {
        packet: 255,
        retries: 3,
    };
}

/// First matching DATA_TRANSFER_STATUS_NTF after the final fragment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    /// Device status. Values 0 and 1 indicate repetition OK and OK.
    pub status: u8,
    /// Number of transmissions reported by the controller.
    pub count: u8,
}
impl Status {
    /// Whether the controller reported success.
    pub const fn success(self) -> bool {
        self.status <= 1
    }
}

/// An exclusive application transmission. Keep the sender to resume
/// after a timeout. Dropping it before completion leaves the client
/// reserved until [`Client::after_reset`]. No packet is retried on an
/// ambiguous SPI error. Cancellation in a transfer requires recovery.
pub struct Sender<'a> {
    tx: &'a mut [u8],
    rx: &'a mut [u8],
    events: Assembler<'a>,
    phase: &'a mut Phase,
    transfer: Transfer<'a>,
}
struct Transfer<'a> {
    flow: &'a mut Flow,
    msg: Message<'a>,
    sequence: u16,
    options: DataOptions,
    offset: usize,
    previous: Option<usize>,
    remaining: u8,
    retry: bool,
    status: Option<Status>,
}

impl Client<'_> {
    /// Reserve the client for a logical DATA_SND built by [`Data::send`].
    /// Supply the active flow, updated through all previous state and
    /// credit notifications. Use a fresh sequence number and check the
    /// negotiated per-session application data limit before submission.
    /// The caller's TX buffer must accommodate the session token and
    /// header. The reply buffer must have room for eight event bytes.
    pub fn sender<'b>(
        &'b mut self,
        flow: &'b mut Flow,
        msg: Message<'b>,
        mut options: DataOptions,
    ) -> Result<Sender<'b>> {
        if self.phase != Phase::Idle {
            return Err(Invalid::Pending.into());
        }
        let data = Data::sent(msg).map_err(|_| Invalid::Packet)?;
        if data.token != flow.token() || flow.state() != State::Active {
            return Err(Invalid::State.into());
        }
        if options.packet < 4 {
            return Err(Invalid::Length.into());
        }
        let capacity = self.tx.len().min(usize::from(u16::MAX)) - uci::HEADER;
        if capacity < 4 || self.reply.len() < 8 {
            return Err(Invalid::Buffer.into());
        }
        options.packet = options.packet.min(capacity as u16);
        self.phase = Phase::Sending(msg.id);
        Ok(Sender {
            tx: self.tx,
            rx: self.rx,
            events: Assembler::new(self.reply),
            phase: &mut self.phase,
            transfer: Transfer {
                flow,
                msg,
                sequence: data.sequence,
                options,
                offset: 0,
                previous: None,
                remaining: 0,
                retry: false,
                status: None,
            },
        })
    }
}

impl Transfer<'_> {
    fn observe(&mut self, n: &Notice<'_>) -> Result<()> {
        self.flow.update(n).map_err(Fault::Uci)?;
        match *n {
            Notice::Credit {
                token,
                available: true,
            } if token == self.flow.token() => {
                if self.retry {
                    return Err(Fault::Uci(uci::Error::Mismatch).into());
                }
                self.previous = None;
            }
            Notice::Transfer {
                token,
                sequence,
                status,
                count,
            } if token == self.flow.token() && sequence == self.sequence => {
                if self.offset != self.msg.payload.len() || self.retry || self.status.is_some() {
                    return Err(Fault::Uci(uci::Error::Mismatch).into());
                }
                self.status = Some(Status { status, count });
                self.previous = None;
            }
            Notice::Error(10) if self.previous.is_some() && self.remaining != 0 && !self.retry => {
                self.remaining -= 1;
                self.retry = true;
            }
            Notice::Device(code) if code != 2 => return Err(Fault::Radio(code).into()),
            Notice::Error(code) => return Err(Fault::Uci(uci::Error::Status(code)).into()),
            _ => {}
        }
        if self.status.is_none() && self.flow.state() != State::Active {
            return Err(Fault::Inactive(self.flow.state()).into());
        }
        Ok(())
    }

    // Reserve exactly one credit. Only an explicit packet retry may
    // reuse its original grant. Advance the offset after the write.
    fn reserve(&mut self) -> Option<(usize, usize)> {
        if self.retry {
            self.retry = false;
            return self.previous.map(|start| (start, self.offset));
        }
        if self.offset == self.msg.payload.len() || !self.flow.take() {
            return None;
        }
        let end = (self.offset + usize::from(self.options.packet)).min(self.msg.payload.len());
        self.previous = Some(self.offset);
        self.remaining = self.options.retries;
        Some((self.offset, end))
    }
}

impl Sender<'_> {
    /// Bytes submitted so far, including the logical application header.
    pub const fn submitted(&self) -> usize {
        self.transfer.offset
    }
    /// Current session state and credits.
    pub const fn flow(&self) -> &Flow {
        self.transfer.flow
    }

    fn track(events: &mut Assembler<'_>, transfer: &mut Transfer<'_>, f: Frame<'_>) -> Result<()> {
        if f.id.kind == Kind::Notification
            && matches!((f.id.group, f.id.opcode), (0, 1 | 7) | (1, 2) | (2, 4 | 5))
            && let Some(m) = events.push(f).map_err(Fault::Uci)?
        {
            transfer.observe(&Notice::parse(m).map_err(Fault::Uci)?)?;
        }
        Ok(())
    }

    async fn advance<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<Option<Status>> {
        if let Some(block) = c.poll(l, h, self.rx).await? {
            if block.layer() == Some(Layer::Uci) {
                let packets = Frames::new(block.bytes).map_err(Fault::Uci)?;
                let mut observed = Ok(());
                for f in packets {
                    event(Incoming::Packet(f));
                    if observed.is_ok() {
                        observed = Self::track(&mut self.events, &mut self.transfer, f);
                    }
                }
                observed?;
            } else {
                event(Incoming::Other(block));
            }
            return Ok(if self.events.pending().is_none() {
                self.transfer.status
            } else {
                None
            });
        }
        if self.events.pending().is_some() {
            return Ok(None);
        }
        if let Some((start, end)) = self.transfer.reserve() {
            let msg = self.transfer.msg;
            let packet = Frame {
                id: msg.id,
                more: end < msg.payload.len(),
                payload: &msg.payload[start..end],
            };
            let n = packet.encode(self.tx).map_err(|_| Invalid::Packet)?;
            c.send(l, h, Layer::Uci, &self.tx[..n]).await?;
            self.transfer.offset = end;
        }
        Ok(None)
    }
    /// Drain one incoming block or submit one fragment. All packets,
    /// including credit and status notifications, reach `event`. This
    /// sender handles its own flow. Update other sessions independently.
    pub async fn step<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<Option<Status>> {
        let id = self.transfer.msg.id;
        match *self.phase {
            Phase::Idle => return Ok(self.transfer.status),
            Phase::Sending(_) => {}
            _ => return Err(Invalid::State.into()),
        }
        *self.phase = Phase::Failed(id);
        let result = self.advance(c, l, h, event).await?;
        *self.phase = if result.is_some() {
            Phase::Idle
        } else {
            Phase::Sending(id)
        };
        Ok(result)
    }
    /// Wait for a matching transfer status under the controller's reply
    /// bound. On a [`Wait::Transfer`] timeout the next call resumes
    /// without republishing any previously submitted bytes.
    pub async fn finish<L: Link + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        c: &mut Controller<L::Pin>,
        l: &mut L,
        h: &H,
        event: &mut impl FnMut(Incoming<'_>),
    ) -> Result<Status> {
        let mut wait = Paced::start(h, Wait::Transfer, c.config().timeouts.reply);
        loop {
            if let Some(result) = self.step(c, l, h, event).await? {
                return wait.ready(Ok(result));
            }
            wait.not_yet_unread().await?;
        }
    }
}

#[cfg(kani)]
#[kani::proof]
#[kani::unwind(3)]
fn retransmission_grant() {
    let mut flow = Flow::new(3);
    flow.update(&Notice::Session {
        token: 3,
        state: 2,
        reason: 0,
    })
    .unwrap();
    let mut raw = [0; 21];
    let msg = Data {
        token: 3,
        peer: 0,
        sequence: 7,
        bytes: &[4; 5],
    }
    .send(&mut raw)
    .unwrap();
    let packet: u16 = kani::any();
    let retries: u8 = kani::any();
    kani::assume(packet >= 4);
    let mut t = Transfer {
        flow: &mut flow,
        msg,
        sequence: 7,
        options: DataOptions { packet, retries },
        offset: 0,
        previous: None,
        remaining: 0,
        retry: false,
        status: None,
    };
    let first = t.reserve().unwrap();
    assert_eq!(first, (0, usize::from(packet.min(21))));
    t.offset = first.1;
    assert!(t.reserve().is_none());
    let retry = t.observe(&Notice::Error(10));
    assert_eq!(retry.is_ok(), retries != 0);
    if retries != 0 {
        assert_eq!(t.remaining, retries - 1);
        assert_eq!(t.reserve(), Some(first));
        assert!(t.reserve().is_none());
    }
    assert!(!t.flow.available());
    t.observe(&Notice::Credit {
        token: 3,
        available: true,
    })
    .unwrap();
    assert!(t.observe(&Notice::Error(10)).is_err());
    let second = t.reserve();
    assert_eq!(second.is_some(), packet < 21);
    if let Some((start, end)) = second {
        assert_eq!(start, first.1);
        assert!(end > start && end <= 21 && end - start <= usize::from(packet));
        assert!(!t.flow.available());
    }
}

//! Shared-memory IRQ samples and owner-side state changes.
//!
//! linux: link_device.c shmem_irq_handler, shmem_tx_state_handler,
//! cmd_handler, cmd_phone_start_handler.
use super::{Controller, State, notify::After};
use crate::{Error, Fault, Invalid, Result, Status};
use cpif::{Command, Flags, Interrupt};
use hw::{Barrier, Diag, DmaBuffer, Fence, lifecycle::enter};

/// Incoming source after platform or MSI routing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Legacy IPC message.
    Message,
    /// FLOWCTL, bit two of CP united status.
    Status,
    /// CP active change.
    Active,
    /// Wake vote.
    Wake,
    /// Radio access change.
    Rat,
}
/// Captured mailbox word. Transfer this sample to the single owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub struct Irq {
    epoch: u64,
    source: Source,
    raw: u32,
}
impl Irq {
    /// IRQ source.
    pub const fn source(self) -> Source {
        self.source
    }
    /// Word sampled at capture time.
    pub const fn raw(self) -> u32 {
        self.raw
    }
}
/// Owner event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Initialize downlink queues before INIT_DONE.
    Init,
    /// CP capabilities accepted. Activate uplink and legacy queues.
    Phone([u32; 2]),
    /// Repeated PHONE_START with the response queued, if any.
    Again(Option<Command>),
    /// CP has left normal IPC.
    Crash(Command),
    /// Other control command for the host.
    Command(Command),
    /// Queue notifications. Peer ACK requests are also remembered
    /// until the corresponding queue is serviced.
    Data(Flags),
    /// CP status change.
    Status(Source, Status),
}

impl<D: DmaBuffer> Controller<D> {
    /// Sample the indicated word once. No acknowledgment is written
    /// into DRAM. The platform masks and acknowledges the MSI.
    pub fn take_irq(&self, b: &(impl Barrier + ?Sized), source: Source) -> Result<Irq> {
        self.live()?;
        let w = self.cfg.map.words;
        let off = if source == Source::Message {
            w.cp_message
        } else {
            w.cp_status
        };
        let raw = self.get(w.resolve(off)?);
        if raw == u32::MAX {
            return Err(Error::Gone);
        }
        b.fence(Fence::DmaRead);
        Ok(Irq {
            epoch: self.epoch,
            source,
            raw,
        })
    }
    /// Process a snapshot once under the single owner's serialization.
    pub fn on_irq(&mut self, h: &(impl Barrier + Diag + ?Sized), irq: Irq) -> Result<Event> {
        if irq.epoch != self.epoch {
            return Err(Invalid::Stale.into());
        }
        self.live()?;
        if irq.source != Source::Message {
            let status = self.cfg.cp.decode(irq.raw)?;
            if irq.source == Source::Status {
                self.data.paused = status.paused;
            }
            return Ok(Event::Status(irq.source, status));
        }
        let word = Interrupt::decode(irq.raw as u16).map_err(|_| Fault::Mailbox(irq.raw))?;
        match word {
            Interrupt::Data(flags) => {
                self.data.requested |= Flags(flags.0 & 0x30);
                Ok(Event::Data(flags))
            }
            Interrupt::Command(cmd) => match cmd {
                Command::CrashReset | Command::CrashExit => {
                    self.lost(h);
                    Ok(Event::Crash(cmd))
                }
                Command::InitStart => {
                    if self.state != State::Boot {
                        return Err(Fault::Command(cmd).into());
                    }
                    if self.pending() {
                        return Err(Invalid::Pending.into());
                    }
                    self.check_tables(h)?;
                    enter(h, &mut self.state, State::Initializing);
                    Ok(Event::Init)
                }
                Command::PhoneStart => self.phone(h),
                _ => Ok(Event::Command(cmd)),
            },
        }
    }
    fn phone(&mut self, h: &(impl Barrier + Diag + ?Sized)) -> Result<Event> {
        if matches!(self.state, State::Ready | State::Announcing) {
            return Ok(Event::Again(None));
        }
        if matches!(self.state, State::Online | State::Holding) {
            return self.again(h);
        }
        if self.state != State::AwaitPhone
            && !(self.state == State::Boot && self.cfg.map.capabilities.is_none())
        {
            return Err(Fault::Command(Command::PhoneStart).into());
        }
        if self.pending() {
            return Err(Invalid::Pending.into());
        }
        let caps = self.check_tables(h).and_then(|()| self.read_caps(h));
        match caps {
            Ok(words) => {
                self.peer = words;
                enter(h, &mut self.state, State::Starting);
                Ok(Event::Phone(words))
            }
            Err(e) => {
                enter(h, &mut self.state, State::Failed);
                Err(e)
            }
        }
    }
    fn again(&mut self, h: &(impl Diag + ?Sized)) -> Result<Event> {
        let count = self.repeats + 1;
        let code = count.saturating_sub(u16::from(self.cfg.retries.normal));
        if code > u16::from(self.cfg.retries.diagnostic) {
            self.pending = super::Pending::default();
            enter(h, &mut self.state, State::Failed);
            return Err(Fault::Repeated.into());
        }
        let ack = if code == 0 {
            self.queue(Command::InitEnd, After::Announce)?;
            enter(h, &mut self.state, State::Announcing);
            Command::InitEnd
        } else {
            let cmd = Command::try_from(code as u8).map_err(Invalid::Frame)?;
            self.queue(cmd, After::None)?;
            cmd
        };
        self.repeats = count;
        Ok(Event::Again(Some(ack)))
    }
}

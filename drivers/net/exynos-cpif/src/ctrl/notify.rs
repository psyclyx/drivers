//! Doorbell reservation. linux: link_device.c pcie_send_ap2cp_irq.
use super::{Controller, State};
use crate::{Invalid, Result};
use cpif::{Command, Flags, Interrupt};
use hw::{Barrier, Clock, Diag, DmaBuffer, Fence, lifecycle::enter};

/// Logical AP-to-CP signal. The host maps each signal to the
/// integration's doorbell number or interrupt source.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Signal {
    /// Message or ROM doorbell.
    Message,
    /// Wake request.
    Wake,
    /// AP status change.
    Status,
    /// AP active state.
    Active,
    /// Display power.
    Display,
    /// PCIe link acknowledgement.
    LinkAck,
    /// UART ownership change.
    Uart,
}
const SIDE: [Signal; 6] = [
    Signal::Wake,
    Signal::Status,
    Signal::Active,
    Signal::Display,
    Signal::LinkAck,
    Signal::Uart,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum After {
    None,
    Image,
    Ack,
    Announce,
}

/// A stable ticket for an already published shared-memory update.
/// The caller retains it while waking the peer or recovering a link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use]
pub struct Notice {
    epoch: u64,
    serial: u64,
    signal: Signal,
    word: Option<Interrupt>,
    after: After,
}
impl Notice {
    /// Logical signal for the transport.
    pub const fn signal(self) -> Signal {
        self.signal
    }
    /// IRQ word published with this notice. ROM and sideband signals
    /// have no accompanying message.
    pub const fn message(self) -> Option<Interrupt> {
        self.word
    }
    /// Is the acknowledgement for a ROM image?
    pub const fn image(self) -> bool {
        matches!(self.after, After::Image)
    }
}

#[derive(Default)]
pub(super) struct Pending {
    serial: u64,
    command: Option<(Command, After)>,
    pub(crate) data: Flags,
    other: u8,
    current: Option<Notice>,
}
impl<D: DmaBuffer> Controller<D> {
    pub(super) fn queue(&mut self, cmd: Command, after: After) -> Result<()> {
        if self.pending.command.is_some() {
            return Err(Invalid::Pending.into());
        }
        self.pending.command = Some((cmd, after));
        Ok(())
    }
    /// Merge packet processor or externally generated queue indications.
    /// This takes responsibility for the bits even when the link is asleep.
    pub fn notify(&mut self, flags: Flags) -> Result<()> {
        if !matches!(
            self.state,
            State::Online | State::Holding | State::Boot | State::Dump
        ) {
            return Err(Invalid::State.into());
        }
        if flags.0 & !0x3f != 0 {
            return Err(Invalid::Field.into());
        }
        self.pending.data |= flags;
        Ok(())
    }
    pub(crate) fn data_notice(&mut self, flags: Flags) {
        self.pending.data |= flags;
    }
    /// Schedule a sideband signal. Use [`Self::notify`] for messages.
    pub fn signal(&mut self, signal: Signal) -> Result<()> {
        self.live()?;
        if signal == Signal::Message {
            return Err(Invalid::Field.into());
        }
        self.pending.other |= 1 << (signal as u8);
        Ok(())
    }
    /// Whether any doorbell is outstanding.
    pub fn pending(&self) -> bool {
        self.pending.current.is_some()
            || self.state == State::Offered
            || self.pending.command.is_some()
            || !self.pending.data.is_empty()
            || self.pending.other != 0
    }
    /// Expose one stable notice. Publish the mailbox before returning.
    /// Repeated calls return the same ticket until [`Self::notified`].
    /// New data may accumulate concurrently with a pending message.
    pub fn publish(&mut self, b: &(impl Barrier + ?Sized)) -> Result<Option<Notice>> {
        self.live()?;
        if let Some(n) = self.pending.current {
            return Ok(Some(n));
        }
        let (signal, word, after) = if self.state == State::Offered {
            (Signal::Message, None, After::Image)
        } else if let Some((cmd, after)) = self.pending.command.take() {
            (Signal::Message, Some(Interrupt::Command(cmd)), after)
        } else if !self.pending.data.is_empty() {
            (
                Signal::Message,
                Some(Interrupt::Data(core::mem::take(&mut self.pending.data))),
                After::None,
            )
        } else if let Some(signal) = SIDE
            .into_iter()
            .find(|s| self.pending.other & (1 << (*s as u8)) != 0)
        {
            self.pending.other &= !(1 << (signal as u8));
            (signal, None, After::None)
        } else {
            return Ok(None);
        };
        b.fence(Fence::DmaWrite);
        if let Some(msg) = word {
            let w = self.cfg.map.words;
            self.put(w.resolve(w.ap_message)?, u32::from(msg.encode()));
        }
        b.fence(Fence::Full);
        self.pending.serial = self.pending.serial.wrapping_add(1);
        let n = Notice {
            epoch: self.epoch,
            serial: self.pending.serial,
            signal,
            word,
            after,
        };
        self.pending.current = Some(n);
        Ok(Some(n))
    }
    /// Confirm that the transport accepted this exact ticket.
    /// Never acknowledge an ambiguous write without reconciling it first.
    pub fn notified(&mut self, h: &(impl Clock + Diag + ?Sized), ticket: Notice) -> Result<()> {
        if self.pending.current != Some(ticket) {
            return Err(Invalid::Stale.into());
        }
        self.pending.current = None;
        match ticket.after {
            After::Image => {
                self.boot.delivered(h.now());
                enter(h, &mut self.state, State::Downloading);
            }
            After::Ack => enter(h, &mut self.state, State::AwaitPhone),
            After::Announce => {
                self.hold = h.now().saturating_add(self.cfg.timeouts.quiet);
                enter(
                    h,
                    &mut self.state,
                    if self.cfg.timeouts.quiet.is_zero() {
                        State::Online
                    } else {
                        State::Holding
                    },
                );
            }
            After::None => {}
        }
        Ok(())
    }
}

//! HCI in-band sleep. RX and TX vote independently for UART activity.
//!
//! linux: hci_qca.c, device_want_to_wakeup, device_want_to_sleep,
//! device_woke_up, hci_ibs_wake_retrans_timeout and hci_ibs_tx_idle_timeout.
//! A selected message only takes effect on [`Ibs::sent`], so FIFO
//! backpressure cannot start a timer or consume an acknowledgement.
use crate::{Fault, Result, wire::Signal};
use core::time::Duration;
use hw::Instant;

/// Host transmit state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tx {
    /// No clock vote.
    Asleep,
    /// One or more WAKE_IND bytes reached the FIFO.
    Waking,
    /// Data may be sent.
    Awake,
}
/// Next action at a packet boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Action {
    /// Wait for work, a timer or a peer response.
    Idle,
    /// Transmit exactly one control byte.
    Send(Signal),
    /// Start or continue the queued frame.
    Data,
}
/// Timing and retry budget.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Policy {
    /// Interval between WAKE_IND attempts.
    pub retransmit: Duration,
    /// Quiet period after the last frame before SLEEP_IND.
    pub idle: Duration,
    /// Maximum number of WAKE_IND messages per wake including the first.
    pub attempts: u8,
}
/// Pure state of a pair of clock votes.
#[derive(Debug, Clone, Copy)]
pub struct Ibs {
    policy: Policy,
    tx: Tx,
    rx: bool,
    ack: bool,
    attempts: u8,
    timer: Instant,
}
impl Ibs {
    /// Both directions asleep, as after qca_open.
    #[must_use]
    pub const fn new(policy: Policy) -> Self {
        Self {
            policy,
            tx: Tx::Asleep,
            rx: false,
            ack: false,
            attempts: 0,
            timer: Instant::ZERO,
        }
    }
    /// Transmit state.
    #[must_use]
    pub const fn tx(&self) -> Tx {
        self.tx
    }
    /// True while the controller holds its host receive vote.
    #[must_use]
    pub const fn receiving(&self) -> bool {
        self.rx
    }
    /// Outstanding host acknowledgement.
    #[must_use]
    pub const fn ack_pending(&self) -> bool {
        self.ack
    }
    /// The port may shut down after the final stop bit.
    #[must_use]
    pub const fn asleep(&self) -> bool {
        matches!(self.tx, Tx::Asleep) && !self.rx && !self.ack
    }
    /// Wake retransmission or TX idle timer.
    #[must_use]
    pub const fn deadline(&self) -> Option<Instant> {
        match self.tx {
            Tx::Asleep => None,
            _ => Some(self.timer),
        }
    }
    /// Accept a control byte. Duplicate wake indications renew the
    /// acknowledgement, while unsolicited ACKs never grant a TX vote.
    pub fn received(&mut self, now: Instant, signal: Signal) {
        match signal {
            Signal::Ack if self.tx == Tx::Waking => {
                self.tx = Tx::Awake;
                self.activity(now);
            }
            Signal::Ack => {}
            Signal::Wake => {
                self.rx = true;
                self.ack = true;
            }
            Signal::Sleep => {
                self.rx = false;
                self.ack = false;
            }
        }
    }
    /// Select output when no frame is partially written. A forced idle
    /// request is used during suspend after queued traffic is drained.
    pub fn action(&self, now: Instant, pending: bool, force_idle: bool) -> Result<Action> {
        if self.ack {
            return Ok(Action::Send(Signal::Ack));
        }
        let action = match self.tx {
            Tx::Asleep if pending => Action::Send(Signal::Wake),
            Tx::Waking if force_idle && !pending => Action::Send(Signal::Sleep),
            Tx::Waking if now >= self.timer => {
                if self.attempts >= self.policy.attempts {
                    return Err(Fault::Wake.into());
                }
                Action::Send(Signal::Wake)
            }
            Tx::Awake if pending => Action::Data,
            Tx::Awake if force_idle || now >= self.timer => Action::Send(Signal::Sleep),
            _ => Action::Idle,
        };
        Ok(action)
    }
    /// Commit one byte accepted by the transmitter.
    pub fn sent(&mut self, now: Instant, signal: Signal) {
        match signal {
            Signal::Ack => self.ack = false,
            Signal::Wake => {
                self.attempts = if self.tx == Tx::Waking {
                    self.attempts.saturating_add(1)
                } else {
                    1
                };
                self.tx = Tx::Waking;
                self.timer = now.saturating_add(self.policy.retransmit);
            }
            Signal::Sleep => {
                self.tx = Tx::Asleep;
                self.attempts = 0;
            }
        }
    }
    /// Extend the idle timer after queuing a frame's last byte.
    pub fn activity(&mut self, now: Instant) {
        if self.tx == Tx::Awake {
            self.timer = now.saturating_add(self.policy.idle);
        }
    }
}

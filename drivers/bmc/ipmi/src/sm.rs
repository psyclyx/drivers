//! The system-interface state machine contract: Linux `struct
//! si_sm_handlers` (`ipmi_si_sm.h`) as a trait, with the results
//! `si_sm_result` and the reasons a state machine records for the control
//! path to log.
//!
//! A state machine here is a plain value that owns its message buffers.
//! [`SystemInterface::step`] is one call of Linux's `event(smi, time)`, given
//! the time now instead of the time since the last call: it reads the
//! status register, performs whatever register accesses that
//! state calls for, and says what to do next. It never waits and never
//! formats; the `async` loop that sleeps between steps lives in
//! [`crate::ctrl::Interface`].

use core::fmt;

use hw::{Instant, Mmio};

use crate::wire::CompletionCode;

/// `enum si_sm_result`: what the state machine wants after a step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmResult {
    /// `SI_SM_CALL_WITHOUT_DELAY`: call again immediately.
    CallWithoutDelay,
    /// `SI_SM_CALL_WITH_DELAY`: delay a little (`SI_SHORT_TIMEOUT_USEC`).
    CallWithDelay,
    /// `SI_SM_CALL_WITH_TICK_DELAY`: delay at least a tick (`SI_TIMEOUT_TIME_USEC`).
    CallWithTickDelay,
    /// `SI_SM_TRANSACTION_COMPLETE`: the result is ready for `get_result`.
    TransactionComplete,
    /// `SI_SM_IDLE`: nothing to do.
    Idle,
    /// `SI_SM_HOSED`: the hardware violated the protocol beyond recovery; the
    /// state machine has reset itself.
    Hosed,
    /// `SI_SM_ATTN`: idle, and the BMC asserts attention.
    Attn,
}

/// Why `start_transaction` refused (the completion codes Linux returns
/// from `start_kcs_transaction` / `bt_start_transaction`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StartError {
    /// Fewer than 2 bytes (`IPMI_REQ_LEN_INVALID_ERR`).
    TooShort,
    /// More than the interface carries (`IPMI_REQ_LEN_EXCEEDED_ERR`).
    TooLong,
    /// A transaction is in progress (`IPMI_NOT_IN_MY_STATE_ERR`).
    NotIdle,
    /// BT is in `LONG_BUSY` (`IPMI_NODE_BUSY_ERR`).
    Busy,
}

impl fmt::Display for StartError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::TooShort => "request shorter than netfn and command",
            Self::TooLong => "request longer than the interface carries",
            Self::NotIdle => "a transaction is in progress",
            Self::Busy => "the BMC is long busy",
        })
    }
}

impl StartError {
    /// The completion code Linux reports to the message layer.
    #[must_use]
    pub const fn completion_code(self) -> CompletionCode {
        match self {
            Self::TooShort => CompletionCode::REQ_LEN_INVALID,
            Self::TooLong => CompletionCode::REQ_LEN_EXCEEDED,
            Self::NotIdle => CompletionCode::NOT_IN_MY_STATE,
            Self::Busy => CompletionCode::NODE_BUSY,
        }
    }
}

/// A diagnostic the state machine recorded (Linux's `dev_warn`/`dev_dbg`
/// lines) for the control path to log; the sync step never formats.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Warning {
    /// KCS: `IBF` stayed set past `ibf_timeout` ("IBF not ready in time").
    KcsIbfTimeout,
    /// KCS: `OBF` stayed clear past `obf_timeout` ("OBF not ready in time").
    KcsObfTimeout,
    /// KCS: the BMC's state was not what the step required
    /// ("State machine not idle at start", "Not in write state ...").
    KcsBadState {
        /// The state the BMC reported (`KCS_*_STATE`).
        got: u8,
    },
    /// KCS: retries exhausted ("kcs hosed").
    KcsHosed,
    /// BT: the request-to-response bound elapsed (`"timeout in <state>"`).
    BtTimeout {
        /// Retries left after this one.
        retries_left: u8,
    },
    /// BT: a response carried a netfn/seq/cmd tuple that was not ours
    /// ("bad packet").
    BtSeqMismatch,
    /// BT: the status never read non-zero ("stuck, try power cycle").
    BtStuck,
    /// BT: a soft reset of the BMC was issued ("BT reset (takes 5 secs)").
    BtReset,
    /// BT: a stale response was drained (`drain_BMC2HOST`).
    BtDrained {
        /// Bytes drained.
        bytes: u8,
    },
    /// BT: a response's length byte was out of range ("bad raw rsp len").
    BtBadLength {
        /// The length byte.
        len: u8,
    },
    /// BT: the BMC stays `B_BUSY`, the interface is `LONG_BUSY`.
    BtLongBusy,
}

impl fmt::Display for Warning {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::KcsIbfTimeout => f.write_str("KCS IBF not ready in time"),
            Self::KcsObfTimeout => f.write_str("KCS OBF not ready in time"),
            Self::KcsBadState { got } => write!(f, "KCS BMC in unexpected state {got}"),
            Self::KcsHosed => f.write_str("KCS hosed"),
            Self::BtTimeout { retries_left } => {
                write!(f, "BT timeout, {retries_left} retries left")
            }
            Self::BtSeqMismatch => f.write_str("BT bad packet (netfn/seq/cmd mismatch)"),
            Self::BtStuck => f.write_str("BT stuck, try power cycle"),
            Self::BtReset => f.write_str("BT BMC soft reset (takes 5 secs)"),
            Self::BtDrained { bytes } => write!(f, "BT drained {bytes} stale bytes"),
            Self::BtBadLength { len } => write!(f, "BT bad raw response length {len}"),
            Self::BtLongBusy => f.write_str("BT BMC long busy"),
        }
    }
}

/// `struct si_sm_handlers`: one system interface's state machine, with
/// its methods named for what they do in the lifecycle (Linux's names in
/// each doc).
///
/// This is the sync primitive under [`Interface`](crate::ctrl::Interface)'s
/// `async` API: [`start`](Self::start) a transaction, call
/// [`step`](Self::step) with the time now until it says
/// [`SmResult::TransactionComplete`] (waiting between calls as
/// [`Timeouts::delay`](crate::ctrl::Timeouts::delay) says, from a timer,
/// a poll loop or the interface's interrupt), then
/// [`take_result`](Self::take_result).
pub trait SystemInterface {
    /// The interface's name for logs (`"kcs"`, `"bt"`).
    const NAME: &'static str;
    /// Bytes of register space the interface spans in register indices
    /// (`init_data`'s return: 2 for KCS, 3 for BT).
    const REGS: u8;

    /// `init_data`: back to idle with the buffers cleared.
    fn reset(&mut self);
    /// `start_transaction`: load `data` (netfn/LUN, cmd, data) and arm the
    /// machine. Fails if a transaction is in progress or the size is wrong.
    fn start(&mut self, data: &[u8]) -> Result<(), StartError>;
    /// `event(smi, time)`: one step at `now`. The machine measures the
    /// time since its previous step itself (the first step after
    /// [`start`](Self::start) or [`reset`](Self::reset) counts zero), so a
    /// caller only reads its clock. Reads and writes registers; never waits.
    fn step<M: Mmio + ?Sized>(&mut self, regs: &M, now: Instant) -> SmResult;
    /// `get_result`: copy the response (netfn/LUN, cmd, completion code,
    /// data) into `out` and return its length; at least 3 bytes when `out`
    /// has room for them, with a synthesised completion code if the BMC
    /// sent fewer.
    fn take_result(&mut self, out: &mut [u8]) -> usize;
    /// `detect`'s first half: does something answer at these registers (a
    /// status register that is not all ones)?
    fn detect<M: Mmio + ?Sized>(&self, regs: &M) -> bool;
    /// Take the interface over from whoever used it before (firmware, a
    /// crashed kernel): what `detect` does before its first transaction
    /// (BT: `reset_flags`; KCS: nothing). Default: nothing.
    fn handoff<M: Mmio + ?Sized>(&mut self, regs: &M) {
        let _ = regs;
    }
    /// Is the machine idle (a transaction may start)?
    fn is_idle(&self) -> bool;
    /// The oldest recorded diagnostic, if any.
    fn take_warning(&mut self) -> Option<Warning>;
}

/// Microseconds from `last` to `now` (zero for the first step, or when the
/// caller's clock went backwards), as the signed countdown unit Linux's
/// state machines use.
#[inline]
pub(crate) fn elapsed_us(last: Option<Instant>, now: Instant) -> i64 {
    match last {
        // u64 nanoseconds / 1000 always fits an i64.
        Some(l) => (now.as_nanos().saturating_sub(l.as_nanos()) / 1000).cast_signed(),
        None => 0,
    }
}

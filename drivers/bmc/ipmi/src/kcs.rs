//! The KCS (Keyboard Controller Style) interface state machine: Linux
//! `drivers/char/ipmi/ipmi_kcs_sm.c`, which is "taken from the state
//! machine in the IPMI spec, pretty much verbatim" (IPMI 2.0 §9.15, the
//! SMS write/read transfer flow charts).
//!
//! [`KcsSm`] is `struct si_sm_data` as a value: the request and response
//! buffers, the position counters, the IBF/OBF countdowns and the retry
//! count. [`KcsSm::step`] is `kcs_event()`: read the status register, wait
//! for IBF to clear ("all states wait for ibf"), then do what the current
//! state calls for. Every register access of every state is exactly where
//! Linux puts it, so a trace of the model matches a trace of Linux.

use hw::{Instant, Mmio};

use crate::regs::{
    KCS_ATN, KCS_DATA, KCS_GET_STATUS_ABORT, KCS_IBF, KCS_IDLE_STATE, KCS_OBF, KCS_READ_BYTE,
    KCS_READ_STATE, KCS_REGS, KCS_STATUS, KCS_WRITE_END, KCS_WRITE_START, KCS_WRITE_STATE,
    RegLayout, kcs_state,
};
use crate::sm::{SmResult, StartError, SystemInterface, Warning, elapsed_us};
use crate::wire::{CompletionCode, IPMI_MAX_MSG_LENGTH};

/// `MAX_KCS_READ_SIZE`.
pub const MAX_KCS_READ_SIZE: usize = IPMI_MAX_MSG_LENGTH;
/// `MAX_KCS_WRITE_SIZE`.
pub const MAX_KCS_WRITE_SIZE: usize = IPMI_MAX_MSG_LENGTH;

/// `enum kcs_states`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum KcsState {
    /// `KCS_IDLE`: doing nothing.
    Idle,
    /// `KCS_START_OP`: a request is loaded, nothing written yet ("added to
    /// the state machine in the spec to wait for the initial IBF").
    StartOp,
    /// `KCS_WAIT_WRITE_START`: `WRITE_START` written.
    WaitWriteStart,
    /// `KCS_WAIT_WRITE`: writing request bytes.
    WaitWrite,
    /// `KCS_WAIT_WRITE_END`: `WRITE_END` written, the last byte still to go.
    WaitWriteEnd,
    /// `KCS_WAIT_READ`: reading the response.
    WaitRead,
    /// `KCS_ERROR0`: entering error recovery; wait for a stale OBF to drain.
    Error0,
    /// `KCS_ERROR1`: abort written, write the zero data byte.
    Error1,
    /// `KCS_ERROR2`: wait for the error status byte.
    Error2,
    /// `KCS_ERROR3`: error status read, wait for the dummy byte, then restart.
    Error3,
    /// `KCS_HOSED`: the hardware failed to follow the state machine.
    Hosed,
}

/// The timing `kcs_event` measures against, in microseconds (`long time`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KcsTiming {
    /// `IBF_RETRY_TIMEOUT`: how long IBF may stay set.
    pub ibf_retry_us: i64,
    /// `OBF_RETRY_TIMEOUT`: how long OBF may stay clear when a byte is due.
    pub obf_retry_us: i64,
    /// `ERROR0_OBF_WAIT_JIFFIES`: how long `ERROR0` waits for a stale OBF
    /// to drain before writing the abort anyway.
    pub error0_obf_wait_us: i64,
    /// `MAX_ERROR_RETRIES`: recoveries before the machine declares itself hosed.
    pub max_error_retries: u32,
}

impl KcsTiming {
    /// Linux's values: 5 s, 5 s, 2 s, 2 retries.
    pub const LINUX: Self = Self {
        ibf_retry_us: 5_000_000,
        obf_retry_us: 5_000_000,
        error0_obf_wait_us: 2_000_000,
        max_error_retries: 2,
    };
}

const WARNINGS: usize = 4;

/// `struct si_sm_data` for KCS.
#[derive(Debug, Clone)]
pub struct KcsSm {
    layout: RegLayout,
    timing: KcsTiming,
    state: KcsState,
    write_data: [u8; MAX_KCS_WRITE_SIZE],
    write_pos: usize,
    write_count: usize,
    orig_write_count: usize,
    read_data: [u8; MAX_KCS_READ_SIZE],
    read_pos: usize,
    truncated: bool,
    error_retries: u32,
    ibf_timeout: i64,
    obf_timeout: i64,
    error0_timeout: i64,
    warnings: [Option<Warning>; WARNINGS],
    nwarnings: usize,
    /// When the previous step ran (`None` before the first of a transaction).
    last: Option<Instant>,
}

impl KcsSm {
    /// `init_kcs_data`: an idle machine over registers laid out as `layout`.
    #[must_use]
    pub const fn new(layout: RegLayout, timing: KcsTiming) -> Self {
        Self {
            layout,
            timing,
            state: KcsState::Idle,
            write_data: [0; MAX_KCS_WRITE_SIZE],
            write_pos: 0,
            write_count: 0,
            orig_write_count: 0,
            read_data: [0; MAX_KCS_READ_SIZE],
            read_pos: 0,
            truncated: false,
            error_retries: 0,
            ibf_timeout: timing.ibf_retry_us,
            obf_timeout: timing.obf_retry_us,
            error0_timeout: 0,
            warnings: [None; WARNINGS],
            nwarnings: 0,
            last: None,
        }
    }

    /// The current state.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> KcsState {
        self.state
    }
    /// The register geometry.
    #[inline]
    #[must_use]
    pub const fn layout(&self) -> RegLayout {
        self.layout
    }
    /// Error recoveries attempted in this transaction.
    #[inline]
    #[must_use]
    pub const fn error_retries(&self) -> u32 {
        self.error_retries
    }
    /// Request bytes still to write.
    #[inline]
    #[must_use]
    pub const fn write_remaining(&self) -> usize {
        self.write_count
    }
    /// Response bytes read so far.
    #[inline]
    #[must_use]
    pub const fn read_len(&self) -> usize {
        self.read_pos
    }
    /// Was the response longer than the buffer?
    #[inline]
    #[must_use]
    pub const fn truncated(&self) -> bool {
        self.truncated
    }

    fn warn(&mut self, w: Warning) {
        if self.nwarnings < WARNINGS {
            self.warnings[self.nwarnings] = Some(w);
            self.nwarnings += 1;
        }
    }

    // --- register access, as `read_status` / `read_data` / `write_cmd` / `write_data`
    #[inline(always)]
    fn read_status<M: Mmio + ?Sized>(&self, regs: &M) -> u8 {
        self.layout.read(regs, KCS_STATUS)
    }
    #[inline(always)]
    fn read_data<M: Mmio + ?Sized>(&self, regs: &M) -> u8 {
        self.layout.read(regs, KCS_DATA)
    }
    #[inline(always)]
    fn write_cmd<M: Mmio + ?Sized>(&self, regs: &M, v: u8) {
        self.layout.write(regs, KCS_STATUS, v);
    }
    #[inline(always)]
    fn write_data<M: Mmio + ?Sized>(&self, regs: &M, v: u8) {
        self.layout.write(regs, KCS_DATA, v);
    }

    /// `write_next_byte`.
    #[inline]
    fn write_next_byte<M: Mmio + ?Sized>(&mut self, regs: &M) {
        self.write_data(regs, self.write_data[self.write_pos]);
        self.write_pos += 1;
        self.write_count -= 1;
    }

    /// `start_error_recovery`.
    fn start_error_recovery(&mut self, reason: Warning) {
        self.warn(reason);
        self.error_retries += 1;
        if self.error_retries > self.timing.max_error_retries {
            self.warn(Warning::KcsHosed);
            self.state = KcsState::Hosed;
        } else {
            self.error0_timeout = self.timing.error0_obf_wait_us;
            self.state = KcsState::Error0;
        }
    }

    /// `read_next_byte`.
    #[inline]
    fn read_next_byte<M: Mmio + ?Sized>(&mut self, regs: &M) {
        if self.read_pos >= MAX_KCS_READ_SIZE {
            // Throw the data away and mark it truncated.
            self.read_data(regs);
            self.truncated = true;
        } else {
            self.read_data[self.read_pos] = self.read_data(regs);
            self.read_pos += 1;
        }
        self.write_data(regs, KCS_READ_BYTE);
    }

    /// `check_ibf`: true when IBF is clear or its timeout fired (and
    /// recovery started), false to come back later.
    #[inline]
    fn check_ibf(&mut self, status: u8, time: i64) -> bool {
        if status & KCS_IBF != 0 {
            self.ibf_timeout -= time;
            if self.ibf_timeout < 0 {
                self.start_error_recovery(Warning::KcsIbfTimeout);
                self.ibf_timeout = self.timing.ibf_retry_us;
                return true;
            }
            return false;
        }
        self.ibf_timeout = self.timing.ibf_retry_us;
        true
    }

    /// `check_obf`: true when OBF is set or its timeout fired.
    #[inline]
    fn check_obf(&mut self, status: u8, time: i64) -> bool {
        if status & KCS_OBF == 0 {
            self.obf_timeout -= time;
            if self.obf_timeout < 0 {
                self.obf_timeout = self.timing.obf_retry_us;
                self.start_error_recovery(Warning::KcsObfTimeout);
                return true;
            }
            return false;
        }
        self.obf_timeout = self.timing.obf_retry_us;
        true
    }

    /// `clear_obf`.
    #[inline]
    fn clear_obf<M: Mmio + ?Sized>(&self, regs: &M, status: u8) {
        if status & KCS_OBF != 0 {
            self.read_data(regs);
        }
    }

    /// Put the machine in `state` (for proof harnesses and the model's tests;
    /// a driver never needs it).
    #[doc(hidden)]
    pub fn force_state(&mut self, state: KcsState) {
        self.state = state;
    }

    /// `restart_kcs_transaction`.
    fn restart<M: Mmio + ?Sized>(&mut self, regs: &M) {
        self.write_count = self.orig_write_count;
        self.write_pos = 0;
        self.read_pos = 0;
        self.state = KcsState::WaitWriteStart;
        self.ibf_timeout = self.timing.ibf_retry_us;
        self.obf_timeout = self.timing.obf_retry_us;
        self.write_cmd(regs, KCS_WRITE_START);
    }

    /// `init_kcs_data` on an existing machine: everything but the layout
    /// and timing.
    fn init(&mut self) {
        self.state = KcsState::Idle;
        self.write_pos = 0;
        self.write_count = 0;
        self.orig_write_count = 0;
        self.read_pos = 0;
        self.error_retries = 0;
        self.truncated = false;
        self.ibf_timeout = self.timing.ibf_retry_us;
        self.obf_timeout = self.timing.obf_retry_us;
    }

    /// `kcs_event`. See the file comment: "divide that flowchart into
    /// sections delimited by 'Wait for IBF' and this will become clear".
    #[inline]
    pub(crate) fn event<M: Mmio + ?Sized>(&mut self, regs: &M, time: i64) -> SmResult {
        let status = self.read_status(regs);

        // ERROR0's wait is wall-clock in Linux (`jiffies` against
        // `error0_timeout`); here it is the same countdown as the others.
        if self.state == KcsState::Error0 {
            self.error0_timeout -= time;
        }

        // All states wait for ibf, so just do it here.
        if !self.check_ibf(status, time) {
            return SmResult::CallWithDelay;
        }

        // Just about everything looks at the KCS state, so grab that, too.
        let state = kcs_state(status);

        match self.state {
            KcsState::Idle => {
                // If there's an interrupt source, turn it off.
                self.clear_obf(regs, status);
                return if status & KCS_ATN != 0 {
                    SmResult::Attn
                } else {
                    SmResult::Idle
                };
            }
            KcsState::StartOp => {
                if state == KCS_IDLE_STATE {
                    self.clear_obf(regs, status);
                    self.write_cmd(regs, KCS_WRITE_START);
                    self.state = KcsState::WaitWriteStart;
                } else {
                    // "State machine not idle at start"
                    self.start_error_recovery(Warning::KcsBadState { got: state });
                }
            }
            KcsState::WaitWriteStart => {
                if state == KCS_WRITE_STATE {
                    self.read_data(regs);
                    if self.write_count == 1 {
                        self.write_cmd(regs, KCS_WRITE_END);
                        self.state = KcsState::WaitWriteEnd;
                    } else {
                        self.write_next_byte(regs);
                        self.state = KcsState::WaitWrite;
                    }
                } else {
                    // "Not in write state at write start"
                    self.start_error_recovery(Warning::KcsBadState { got: state });
                }
            }
            KcsState::WaitWrite => {
                if state == KCS_WRITE_STATE {
                    self.clear_obf(regs, status);
                    if self.write_count == 1 {
                        self.write_cmd(regs, KCS_WRITE_END);
                        self.state = KcsState::WaitWriteEnd;
                    } else {
                        self.write_next_byte(regs);
                    }
                } else {
                    // "Not in write state for write"
                    self.start_error_recovery(Warning::KcsBadState { got: state });
                }
            }
            KcsState::WaitWriteEnd => {
                if state == KCS_WRITE_STATE {
                    self.clear_obf(regs, status);
                    self.write_next_byte(regs);
                    self.state = KcsState::WaitRead;
                } else {
                    // "Not in write state for write end"
                    self.start_error_recovery(Warning::KcsBadState { got: state });
                }
            }
            KcsState::WaitRead => {
                if state != KCS_READ_STATE && state != KCS_IDLE_STATE {
                    // "Not in read or idle in read state"
                    self.start_error_recovery(Warning::KcsBadState { got: state });
                } else if state == KCS_READ_STATE {
                    if !self.check_obf(status, time) {
                        return SmResult::CallWithDelay;
                    }
                    self.read_next_byte(regs);
                } else {
                    // Not exactly the spec: some broken hardware never
                    // writes the final dummy byte, so OBF never goes high
                    // here. Go straight to idle; idle clears a late OBF.
                    self.clear_obf(regs, status);
                    self.orig_write_count = 0;
                    self.state = KcsState::Idle;
                    return SmResult::TransactionComplete;
                }
            }
            KcsState::Error0 => {
                self.clear_obf(regs, status);
                let status = self.read_status(regs);
                if status & KCS_OBF != 0 && self.error0_timeout > 0 {
                    // controller isn't responding
                    return SmResult::CallWithTickDelay;
                }
                self.write_cmd(regs, KCS_GET_STATUS_ABORT);
                self.state = KcsState::Error1;
            }
            KcsState::Error1 => {
                self.clear_obf(regs, status);
                self.write_data(regs, 0);
                self.state = KcsState::Error2;
            }
            KcsState::Error2 => {
                if state == KCS_READ_STATE {
                    if !self.check_obf(status, time) {
                        return SmResult::CallWithDelay;
                    }
                    self.clear_obf(regs, status);
                    self.write_data(regs, KCS_READ_BYTE);
                    self.state = KcsState::Error3;
                } else {
                    // "Not in read state for error2"
                    self.start_error_recovery(Warning::KcsBadState { got: state });
                }
            }
            KcsState::Error3 => {
                if state == KCS_IDLE_STATE {
                    if !self.check_obf(status, time) {
                        return SmResult::CallWithDelay;
                    }
                    self.clear_obf(regs, status);
                    if self.orig_write_count == 0 {
                        self.state = KcsState::Idle;
                        return SmResult::TransactionComplete;
                    }
                    self.restart(regs);
                } else {
                    // "Not in idle state for error3"
                    self.start_error_recovery(Warning::KcsBadState { got: state });
                }
            }
            KcsState::Hosed => {}
        }

        if self.state == KcsState::Hosed {
            self.init();
            return SmResult::Hosed;
        }
        SmResult::CallWithoutDelay
    }
}

impl KcsSm {
    /// Load and arm a transaction (the body of Linux's `start_transaction`).
    fn arm(&mut self, data: &[u8]) -> Result<(), StartError> {
        if data.len() < 2 {
            return Err(StartError::TooShort);
        }
        if data.len() > MAX_KCS_WRITE_SIZE {
            return Err(StartError::TooLong);
        }
        if self.state != KcsState::Idle && self.state != KcsState::Hosed {
            return Err(StartError::NotIdle);
        }
        self.error_retries = 0;
        self.write_data[..data.len()].copy_from_slice(data);
        self.write_count = data.len();
        self.orig_write_count = data.len();
        self.write_pos = 0;
        self.read_pos = 0;
        self.truncated = false;
        self.state = KcsState::StartOp;
        self.ibf_timeout = self.timing.ibf_retry_us;
        self.obf_timeout = self.timing.obf_retry_us;
        Ok(())
    }
}

impl SystemInterface for KcsSm {
    const NAME: &'static str = "kcs";
    const REGS: u8 = KCS_REGS;

    fn reset(&mut self) {
        self.init();
        self.last = None;
        self.nwarnings = 0;
        self.warnings = [None; WARNINGS];
    }

    /// `start_kcs_transaction`.
    fn start(&mut self, data: &[u8]) -> Result<(), StartError> {
        let r = self.arm(data);
        if r.is_ok() {
            self.last = None;
        }
        r
    }

    #[inline]
    fn step<M: Mmio + ?Sized>(&mut self, regs: &M, now: Instant) -> SmResult {
        let time = elapsed_us(self.last, now);
        self.last = Some(now);
        self.event(regs, time)
    }

    /// `get_kcs_result`: at least 3 bytes when `out` holds them, with
    /// `IPMI_ERR_UNSPECIFIED` as the completion code of a response that
    /// was shorter, and `IPMI_ERR_MSG_TRUNCATED` for one that was longer
    /// than the buffers.
    fn take_result(&mut self, out: &mut [u8]) -> usize {
        if out.len() < self.read_pos {
            self.read_pos = out.len();
            self.truncated = true;
        }
        out[..self.read_pos].copy_from_slice(&self.read_data[..self.read_pos]);
        if out.len() >= 3 && self.read_pos < 3 {
            // Guarantee at least 3 bytes, with an error in the third.
            out[2] = CompletionCode::UNSPECIFIED.0;
            self.read_pos = 3;
        }
        if self.truncated {
            if out.len() >= 3 {
                out[2] = CompletionCode::MSG_TRUNCATED.0;
            }
            self.truncated = false;
        }
        self.read_pos
    }

    /// `kcs_detect`: "it's impossible for the KCS status register to be all
    /// 1's ... but that's what you get from reading a bogus address".
    fn detect<M: Mmio + ?Sized>(&self, regs: &M) -> bool {
        self.read_status(regs) != 0xff
    }

    fn is_idle(&self) -> bool {
        matches!(self.state, KcsState::Idle | KcsState::Hosed)
    }

    fn take_warning(&mut self) -> Option<Warning> {
        if self.nwarnings == 0 {
            return None;
        }
        let w = self.warnings[0];
        self.warnings.copy_within(1..WARNINGS, 0);
        self.warnings[WARNINGS - 1] = None;
        self.nwarnings -= 1;
        w
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    fn sm() -> KcsSm {
        KcsSm::new(RegLayout::DEFAULT, KcsTiming::LINUX)
    }

    #[test]
    fn start_rules() {
        let mut k = sm();
        assert_eq!(k.start(&[1]), Err(StartError::TooShort));
        let big = [0u8; MAX_KCS_WRITE_SIZE + 1];
        assert_eq!(k.start(&big), Err(StartError::TooLong));
        assert!(k.is_idle());
        assert_eq!(k.start(&[0x18, 0x01]), Ok(()));
        assert_eq!(k.state(), KcsState::StartOp);
        assert!(!k.is_idle());
        assert_eq!(k.start(&[0x18, 0x01]), Err(StartError::NotIdle));
        assert_eq!(k.write_remaining(), 2);
    }

    #[test]
    fn write_start_is_written_when_idle() {
        let m = ArrayMmio::<1>::new();
        let mut k = sm();
        k.start(&[0x18, 0x01]).unwrap();
        // Status idle, IBF clear: WRITE_START goes to the command register (byte 1).
        assert_eq!(k.event(&m, 0), SmResult::CallWithoutDelay);
        assert_eq!(k.state(), KcsState::WaitWriteStart);
        assert_eq!(m.read8(1), KCS_WRITE_START);
        // IBF set: wait.
        m.set_word(0, u32::from(KCS_IBF | KCS_WRITE_STATE << 6) << 8);
        assert_eq!(k.event(&m, 1000), SmResult::CallWithDelay);
        assert_eq!(k.state(), KcsState::WaitWriteStart);
        // IBF set for too long: recovery starts and, as in Linux (check_ibf
        // falls through into the KCS_ERROR0 case), the abort goes out in
        // the same step.
        assert_eq!(k.event(&m, 5_000_000), SmResult::CallWithoutDelay);
        assert_eq!(k.state(), KcsState::Error1);
        assert_eq!(m.read8(1), KCS_GET_STATUS_ABORT);
        assert_eq!(k.take_warning(), Some(Warning::KcsIbfTimeout));
        assert_eq!(k.take_warning(), None);
    }

    #[test]
    fn get_result_synthesises_three_bytes() {
        let mut k = sm();
        let mut out = [0u8; 8];
        assert_eq!(k.take_result(&mut out), 3);
        assert_eq!(out[2], CompletionCode::UNSPECIFIED.0);
        let mut k = sm();
        k.read_data[..5].copy_from_slice(&[0x1c, 1, 0, 0x20, 1]);
        k.read_pos = 5;
        let mut small = [0u8; 4];
        assert_eq!(k.take_result(&mut small), 4);
        assert_eq!(small[2], CompletionCode::MSG_TRUNCATED.0);
        let mut tiny = [0u8; 2];
        let mut k = sm();
        assert_eq!(k.take_result(&mut tiny), 0);
    }

    #[test]
    fn presence_is_not_all_ones() {
        let m = ArrayMmio::<1>::new();
        let k = sm();
        assert!(k.detect(&m));
        m.set_word(0, 0xffff_ffff);
        assert!(!k.detect(&m));
    }
}

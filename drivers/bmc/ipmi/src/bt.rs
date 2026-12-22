//! The BT (Block Transfer) interface state machine: Linux
//! `drivers/char/ipmi/ipmi_bt_sm.c` (IPMI 2.0 §11, the BT interface).
//!
//! [`BtSm`] is `struct si_sm_data` as a value: the framed request
//! (`[len, netfn/lun, seq, cmd, data...]`), the response, the sequence
//! number, the request-to-response countdown and the retry count.
//! [`BtSm::step`] is `bt_event()`; the states are "written in chronological
//! order and usually cover multiple rows of the state table discussion in
//! the IPMI spec". Every register access is where Linux puts it.

use hw::{Instant, Mmio};

use crate::regs::{
    BT_B_BUSY, BT_B2H_ATN, BT_BMC_HWRST, BT_CLR_RD_PTR, BT_CLR_WR_PTR, BT_CTRL, BT_DATA, BT_H_BUSY,
    BT_H2B_ATN, BT_INTMASK, BT_REGS, BT_SMS_ATN, RegLayout,
};
use crate::sm::{SmResult, StartError, SystemInterface, Warning, elapsed_us};
use crate::wire::{CompletionCode, IPMI_MAX_MSG_LENGTH};

/// `enum bt_states`. "Order is critical in this list": the step compares
/// states by position.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum BtState {
    /// `BT_STATE_IDLE`.
    Idle = 0,
    /// `BT_STATE_XACTION_START`: wait for the BMC to be free.
    XactionStart = 1,
    /// `BT_STATE_WRITE_BYTES`: write the whole request and raise `H2B_ATN`.
    WriteBytes = 2,
    /// `BT_STATE_WRITE_CONSUME`: wait for the BMC to take it.
    WriteConsume = 3,
    /// `BT_STATE_READ_WAIT`: wait for `B2H_ATN`.
    ReadWait = 4,
    /// `BT_STATE_CLEAR_B2H`: make sure `B2H_ATN` cleared.
    ClearB2h = 5,
    /// `BT_STATE_READ_BYTES`: read the whole response.
    ReadBytes = 6,
    /// `BT_STATE_RESET1`: reset the flags, drain a stale response.
    Reset1 = 7,
    /// `BT_STATE_RESET2`: send a Warm Reset to the BMC.
    Reset2 = 8,
    /// `BT_STATE_RESET3`: hold off for `BT_RESET_DELAY`.
    Reset3 = 9,
    /// `BT_STATE_RESTART`: start the transaction over, keeping retries and seq.
    Restart = 10,
    /// `BT_STATE_PRINTME`: never a real state; the debug-print sentinel.
    PrintMe = 11,
    /// `BT_STATE_LONG_BUSY`: the BMC stays busy (for example after a firmware
    /// update). "BT doesn't get hosed :-)".
    LongBusy = 12,
}

/// The timing `bt_event` measures against.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BtTiming {
    /// `BT_NORMAL_TIMEOUT`: request-to-response bound in microseconds
    /// (`BT_CAP_req2rsp` before Get BT Capabilities says otherwise).
    pub req2rsp_us: i64,
    /// `BT_NORMAL_RETRY_LIMIT` (`BT_CAP_retries`).
    pub retries: u8,
    /// `BT_RESET_DELAY`: hold-off after a warm reset, microseconds.
    pub reset_delay_us: i64,
}

impl BtTiming {
    /// Linux's values: 5 s, 2 retries, 6 s.
    pub const LINUX: Self = Self {
        req2rsp_us: 5_000_000,
        retries: 2,
        reset_delay_us: 6_000_000,
    };
}

const BUF: usize = IPMI_MAX_MSG_LENGTH + 2;

/// The longest request BT can frame: the length byte counts the request
/// plus the sequence byte and is one byte wide, so `size + 1 <= 255`.
/// Linux checks only `IPMI_MAX_MSG_LENGTH` (272) and lets `write_data[0]`
/// wrap for 255..=272-byte requests; here they are refused as too long.
pub const MAX_BT_REQUEST: usize = 254;
const WARNINGS: usize = 4;

/// `struct si_sm_data` for BT.
#[derive(Debug, Clone)]
pub struct BtSm {
    layout: RegLayout,
    timing: BtTiming,
    state: BtState,
    seq: u8,
    write_data: [u8; BUF],
    write_count: usize,
    read_data: [u8; BUF],
    read_count: usize,
    truncated: bool,
    timeout: i64,
    error_retries: u8,
    nonzero_status: u8,
    cap_req2rsp: i64,
    cap_retries: u8,
    warnings: [Option<Warning>; WARNINGS],
    nwarnings: usize,
    /// When the previous step ran (`None` before the first of a transaction).
    last: Option<Instant>,
}

impl BtSm {
    /// `bt_init_data`: an idle machine over registers laid out as `layout`.
    #[must_use]
    pub const fn new(layout: RegLayout, timing: BtTiming) -> Self {
        Self {
            layout,
            timing,
            state: BtState::Idle,
            seq: 0,
            write_data: [0; BUF],
            write_count: 0,
            read_data: [0; BUF],
            read_count: 0,
            truncated: false,
            timeout: 0,
            error_retries: 0,
            nonzero_status: 0,
            cap_req2rsp: timing.req2rsp_us,
            cap_retries: timing.retries,
            warnings: [None; WARNINGS],
            nwarnings: 0,
            last: None,
        }
    }

    /// The current state.
    #[inline]
    #[must_use]
    pub const fn state(&self) -> BtState {
        self.state
    }
    /// The register geometry.
    #[inline]
    #[must_use]
    pub const fn layout(&self) -> RegLayout {
        self.layout
    }
    /// The sequence number the next request will carry.
    #[inline]
    #[must_use]
    pub const fn seq(&self) -> u8 {
        self.seq
    }
    /// Retries so far in this transaction.
    #[inline]
    #[must_use]
    pub const fn error_retries(&self) -> u8 {
        self.error_retries
    }
    /// The request-to-response bound in use (`BT_CAP_req2rsp`), microseconds.
    #[inline]
    #[must_use]
    pub const fn req2rsp_us(&self) -> i64 {
        self.cap_req2rsp
    }
    /// The retry limit in use (`BT_CAP_retries`).
    #[inline]
    #[must_use]
    pub const fn retries(&self) -> u8 {
        self.cap_retries
    }
    /// Microseconds left before the current wait times out.
    #[inline]
    #[must_use]
    pub const fn timeout_remaining_us(&self) -> i64 {
        self.timeout
    }

    /// Apply what Get BT Interface Capabilities said (`bt_detect`:
    /// `BT_CAP_req2rsp = BT_CAP[6] * USEC_PER_SEC; BT_CAP_retries = BT_CAP[7]`).
    pub fn set_capabilities(&mut self, req2rsp_secs: u8, retries: u8) {
        self.cap_req2rsp = i64::from(req2rsp_secs) * 1_000_000;
        self.cap_retries = retries;
    }

    fn warn(&mut self, w: Warning) {
        if self.nwarnings < WARNINGS {
            self.warnings[self.nwarnings] = Some(w);
            self.nwarnings += 1;
        }
    }

    // --- register access: `BT_STATUS`, `BT_CONTROL`, `BMC2HOST`, `HOST2BMC`, `BT_INTMASK_R/W`
    #[inline(always)]
    fn status<M: Mmio + ?Sized>(&self, regs: &M) -> u8 {
        self.layout.read(regs, BT_CTRL)
    }
    #[inline(always)]
    fn control<M: Mmio + ?Sized>(&self, regs: &M, v: u8) {
        self.layout.write(regs, BT_CTRL, v);
    }
    #[inline(always)]
    fn bmc2host<M: Mmio + ?Sized>(&self, regs: &M) -> u8 {
        self.layout.read(regs, BT_DATA)
    }
    #[inline(always)]
    fn host2bmc<M: Mmio + ?Sized>(&self, regs: &M, v: u8) {
        self.layout.write(regs, BT_DATA, v);
    }
    #[inline(always)]
    fn intmask_r<M: Mmio + ?Sized>(&self, regs: &M) -> u8 {
        self.layout.read(regs, BT_INTMASK)
    }
    #[inline(always)]
    fn intmask_w<M: Mmio + ?Sized>(&self, regs: &M, v: u8) {
        self.layout.write(regs, BT_INTMASK, v);
    }

    /// `force_result`: jam a completion code into the response.
    fn force_result(&mut self, cc: CompletionCode) {
        self.read_data[0] = 4;
        self.read_data[1] = self.write_data[1] | 4;
        self.read_data[2] = self.write_data[2];
        self.read_data[3] = self.write_data[3];
        self.read_data[4] = cc.0;
        self.read_count = 5;
    }

    /// Put the machine in `state` (for proof harnesses; a driver never needs it).
    #[doc(hidden)]
    pub fn force_state(&mut self, state: BtState) {
        self.state = state;
    }

    /// `reset_flags`: clear `H_BUSY` if set, reset the write pointer, clear
    /// `SMS_ATN`, pulse `BMC_HWRST`. `bt_detect` does this before anything
    /// else; [`crate::ctrl::Interface::identify`] calls it through
    /// [`SystemInterface::handoff`].
    pub fn reset_flags<M: Mmio + ?Sized>(&mut self, regs: &M) {
        if self.status(regs) & BT_H_BUSY != 0 {
            self.control(regs, BT_H_BUSY); // force clear
        }
        self.control(regs, BT_CLR_WR_PTR); // always reset
        self.control(regs, BT_SMS_ATN); // always clear
        self.intmask_w(regs, BT_BMC_HWRST);
    }

    /// `drain_BMC2HOST`: get rid of an unwanted/stale response.
    fn drain<M: Mmio + ?Sized>(&mut self, regs: &M) {
        if self.status(regs) & BT_B2H_ATN == 0 {
            return; // Not signalling a response
        }
        self.control(regs, BT_H_BUSY); // now set
        self.control(regs, BT_B2H_ATN); // always clear
        self.status(regs); // pause
        self.control(regs, BT_B2H_ATN); // some BMCs are stubborn
        self.control(regs, BT_CLR_RD_PTR); // always reset
        let size = self.bmc2host(regs);
        for _ in 0..size {
            self.bmc2host(regs);
        }
        self.control(regs, BT_H_BUSY); // now clear
        self.warn(Warning::BtDrained { bytes: size });
    }

    /// `write_all_bytes`.
    #[inline]
    fn write_all_bytes<M: Mmio + ?Sized>(&self, regs: &M) {
        for &b in &self.write_data[..self.write_count] {
            self.host2bmc(regs, b);
        }
    }

    /// `read_all_bytes`: true when the response is ours (or unusable and
    /// marked truncated, "let next XACTION START clean it up").
    fn read_all_bytes<M: Mmio + ?Sized>(&mut self, regs: &M) -> bool {
        // length is "framing info", minimum = 4: NetFn, Seq, Cmd, cCode.
        let len = self.bmc2host(regs);
        self.read_data[0] = len;
        self.read_count = usize::from(len);
        if self.read_count < 4 || self.read_count >= IPMI_MAX_MSG_LENGTH {
            self.warn(Warning::BtBadLength { len });
            self.truncated = true;
            return true;
        }
        for i in 1..=self.read_count {
            self.read_data[i] = self.bmc2host(regs);
        }
        self.read_count += 1; // Account internally for length byte
        // per the spec, the (NetFn[1], Seq[2], Cmd[3]) tuples must match
        if self.read_data[3] == self.write_data[3]
            && self.read_data[2] == self.write_data[2]
            && (self.read_data[1] & 0xf8) == (self.write_data[1] & 0xf8)
        {
            return true;
        }
        self.warn(Warning::BtSeqMismatch);
        false
    }

    /// `error_recovery`: restart if retries are left, else reset the BMC
    /// (early in life) or return an error completion code.
    fn error_recovery(&mut self, status: u8, cc: CompletionCode) -> SmResult {
        self.timeout = self.cap_req2rsp;
        self.error_retries = self.error_retries.saturating_add(1);
        if self.error_retries < self.cap_retries {
            self.warn(Warning::BtTimeout {
                retries_left: self.cap_retries - self.error_retries,
            });
            self.state = BtState::Restart;
            return SmResult::CallWithoutDelay;
        }
        self.warn(Warning::BtTimeout { retries_left: 0 });
        if self.nonzero_status == 0 {
            self.warn(Warning::BtStuck);
        } else if self.seq <= self.cap_retries {
            // this is most likely during insmod
            self.warn(Warning::BtReset);
            self.state = BtState::Reset1;
            return SmResult::CallWithoutDelay;
        }
        // Concoct a useful error message, set up the next state, and be done.
        self.state = BtState::Idle;
        let mut cc = cc;
        if cc == CompletionCode::TIMEOUT && status & BT_B_BUSY != 0 {
            cc = CompletionCode::NODE_BUSY;
            self.state = BtState::LongBusy;
            self.warn(Warning::BtLongBusy);
        }
        self.force_result(cc);
        SmResult::TransactionComplete
    }

    /// `bt_init_data` on an existing machine (Linux's `memset` then
    /// defaults: the sequence number and the learned capabilities reset too).
    fn init(&mut self) {
        self.state = BtState::Idle;
        self.seq = 0;
        self.write_count = 0;
        self.read_count = 0;
        self.truncated = false;
        self.timeout = 0;
        self.error_retries = 0;
        self.nonzero_status = 0;
        self.cap_req2rsp = self.timing.req2rsp_us;
        self.cap_retries = self.timing.retries;
    }

    /// `bt_event`.
    #[inline]
    pub(crate) fn event<M: Mmio + ?Sized>(&mut self, regs: &M, time: i64) -> SmResult {
        let status = self.status(regs);
        self.nonzero_status |= status;

        // A stale response from a command that timed out would get in the
        // way of a new one; drain it, hopefully during IDLE.
        if self.state < BtState::WriteBytes && status & BT_B2H_ATN != 0 {
            self.drain(regs);
            return SmResult::CallWithDelay;
        }

        if self.state != BtState::Idle && self.state < BtState::PrintMe {
            // check timeout
            self.timeout -= time;
            if self.timeout < 0 && self.state < BtState::Reset1 {
                return self.error_recovery(status, CompletionCode::TIMEOUT);
            }
        }

        match self.state {
            BtState::Idle => {
                if status & BT_SMS_ATN != 0 {
                    self.control(regs, BT_SMS_ATN); // clear it
                    return SmResult::Attn;
                }
                if status & BT_H_BUSY != 0 {
                    self.control(regs, BT_H_BUSY); // clear a leftover H_BUSY
                }
                SmResult::Idle
            }
            BtState::XactionStart => {
                if status & (BT_B_BUSY | BT_H2B_ATN) != 0 {
                    return SmResult::CallWithDelay;
                }
                if self.status(regs) & BT_H_BUSY != 0 {
                    self.control(regs, BT_H_BUSY); // force clear
                }
                self.state = BtState::WriteBytes;
                SmResult::CallWithoutDelay
            }
            BtState::WriteBytes => {
                if status & BT_H_BUSY != 0 {
                    self.control(regs, BT_H_BUSY); // clear
                }
                self.control(regs, BT_CLR_WR_PTR);
                self.write_all_bytes(regs);
                self.control(regs, BT_H2B_ATN); // can clear too fast to catch
                self.state = BtState::WriteConsume;
                SmResult::CallWithoutDelay
            }
            BtState::WriteConsume => {
                if status & (BT_B_BUSY | BT_H2B_ATN) != 0 {
                    return SmResult::CallWithDelay;
                }
                self.state = BtState::ReadWait;
                SmResult::CallWithoutDelay
            }
            // Spinning hard can suppress B2H_ATN and force a timeout
            BtState::ReadWait => {
                if status & BT_B2H_ATN == 0 {
                    return SmResult::CallWithDelay;
                }
                self.control(regs, BT_H_BUSY); // set
                // Some BMCs don't clear B2H_ATN with one hit; fast-path a
                // workaround without too much penalty to the general case.
                self.control(regs, BT_B2H_ATN); // clear it to ACK the BMC
                self.state = BtState::ClearB2h;
                SmResult::CallWithoutDelay
            }
            BtState::ClearB2h => {
                if status & BT_B2H_ATN != 0 {
                    // keep hitting it
                    self.control(regs, BT_B2H_ATN);
                    return SmResult::CallWithDelay;
                }
                self.state = BtState::ReadBytes;
                SmResult::CallWithoutDelay
            }
            BtState::ReadBytes => {
                if status & BT_H_BUSY == 0 {
                    // check in case of retry
                    self.control(regs, BT_H_BUSY);
                }
                self.control(regs, BT_CLR_RD_PTR); // start of BMC2HOST buffer
                let mine = self.read_all_bytes(regs);
                self.control(regs, BT_H_BUSY); // NOW clear
                if !mine {
                    // Not my message
                    self.state = BtState::ReadWait;
                    return SmResult::CallWithoutDelay;
                }
                self.state = BtState::Idle; // `bt->complete`
                SmResult::TransactionComplete
            }
            BtState::LongBusy => {
                // For example: after FW update
                if status & BT_B_BUSY == 0 {
                    self.reset_flags(regs); // next state is now IDLE
                    self.init();
                }
                SmResult::CallWithDelay
            }
            BtState::Reset1 => {
                self.reset_flags(regs);
                self.drain(regs);
                self.state = BtState::Reset2;
                SmResult::CallWithDelay
            }
            BtState::Reset2 => {
                // Send a soft reset
                self.control(regs, BT_CLR_WR_PTR);
                self.host2bmc(regs, 3); // number of bytes following
                self.host2bmc(regs, 0x18); // NetFn/LUN == Application, LUN 0
                self.host2bmc(regs, 42); // Sequence number
                self.host2bmc(regs, 3); // Cmd == Soft reset
                self.control(regs, BT_H2B_ATN);
                self.timeout = self.timing.reset_delay_us;
                self.state = BtState::Reset3;
                SmResult::CallWithDelay
            }
            BtState::Reset3 => {
                // Hold off everything for a bit
                if self.timeout > 0 {
                    return SmResult::CallWithDelay;
                }
                self.drain(regs);
                self.state = BtState::Restart;
                SmResult::CallWithDelay
            }
            BtState::Restart => {
                // don't reset retries or seq!
                self.read_count = 0;
                self.nonzero_status = 0;
                self.timeout = self.cap_req2rsp;
                self.state = BtState::XactionStart;
                SmResult::CallWithDelay
            }
            // should never occur
            BtState::PrintMe => self.error_recovery(status, CompletionCode::UNSPECIFIED),
        }
    }
}

impl BtSm {
    /// Load and arm a transaction (the body of Linux's `start_transaction`).
    fn arm(&mut self, data: &[u8]) -> Result<(), StartError> {
        if data.len() < 2 {
            return Err(StartError::TooShort);
        }
        if data.len() > MAX_BT_REQUEST {
            return Err(StartError::TooLong);
        }
        if self.state == BtState::LongBusy {
            return Err(StartError::Busy);
        }
        if self.state != BtState::Idle {
            return Err(StartError::NotIdle);
        }
        self.write_data[0] = (data.len() + 1) as u8; // all data plus seq byte
        self.write_data[1] = data[0]; // NetFn/LUN
        self.write_data[2] = self.seq;
        self.seq = self.seq.wrapping_add(1);
        self.write_data[3..3 + data.len() - 1].copy_from_slice(&data[1..]);
        self.write_count = data.len() + 2;
        self.error_retries = 0;
        self.nonzero_status = 0;
        self.truncated = false;
        self.state = BtState::XactionStart;
        self.timeout = self.cap_req2rsp;
        self.force_result(CompletionCode::UNSPECIFIED);
        Ok(())
    }
}

impl SystemInterface for BtSm {
    const NAME: &'static str = "bt";
    const REGS: u8 = BT_REGS;

    fn reset(&mut self) {
        self.init();
        self.last = None;
        self.nwarnings = 0;
        self.warnings = [None; WARNINGS];
    }

    /// `bt_start_transaction`: frame the request as `[size + 1, netfn/lun,
    /// seq, cmd, data...]` and arm the machine.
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

    /// `bt_get_result`: strip the length and seq bytes. Needs at least 3
    /// bytes of `out` (returns 0 otherwise).
    fn take_result(&mut self, out: &mut [u8]) -> usize {
        if out.len() < 3 {
            return 0;
        }
        let mut msg_len = self.read_count.wrapping_sub(2); // account for length & seq
        if self.read_count < 5 || msg_len > IPMI_MAX_MSG_LENGTH {
            self.force_result(CompletionCode::UNSPECIFIED);
            msg_len = 3;
        }
        out[0] = self.read_data[1];
        out[1] = self.read_data[3];
        if out.len() < msg_len || self.truncated {
            out[2] = CompletionCode::MSG_TRUNCATED.0;
            msg_len = 3;
        } else {
            out[2..msg_len].copy_from_slice(&self.read_data[4..4 + msg_len - 2]);
        }
        msg_len
    }

    /// `bt_detect`'s first test: "it's impossible for the BT status and
    /// interrupt registers to be all 1's".
    fn detect<M: Mmio + ?Sized>(&self, regs: &M) -> bool {
        !(self.status(regs) == 0xff && self.intmask_r(regs) == 0xff)
    }

    /// `bt_detect`'s `reset_flags` before the capabilities probe.
    fn handoff<M: Mmio + ?Sized>(&mut self, regs: &M) {
        self.reset_flags(regs);
    }

    fn is_idle(&self) -> bool {
        self.state == BtState::Idle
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

#[cfg(kani)]
impl BtSm {
    /// More microseconds than `elapsed_us` can return.
    pub(crate) const LONGEST: i64 = (u64::MAX / 1000) as i64;

    /// The machine in any state that use can bring about, `PrintMe` too, with
    /// a request of up to three bytes (each more is one more write).
    pub(crate) fn any(layout: RegLayout, state: BtState) -> Self {
        let mut b = Self::new(layout, BtTiming::LINUX);
        b.state = state;
        b.set_capabilities(kani::any(), kani::any());
        (b.seq, b.error_retries, b.nonzero_status) = (kani::any(), kani::any(), kani::any());
        (b.write_data, b.write_count) = (kani::any(), kani::any());
        (b.read_data, b.read_count) = (kani::any(), kani::any());
        (b.truncated, b.timeout) = (kani::any(), kani::any());
        // What a warning says decides nothing.
        b.nwarnings = kani::any();
        kani::assume(b.write_count <= 5 && b.valid());
        b
    }
    /// What holds between any two steps. Only a reset lets the countdown run
    /// below zero, and by no more than one step.
    pub(crate) fn valid(&self) -> bool {
        let least = match self.state {
            BtState::Reset2 | BtState::Restart => -Self::LONGEST,
            _ => 0,
        };
        self.write_count <= MAX_BT_REQUEST + 2
            && self.read_count <= 256
            && self.nwarnings <= WARNINGS
            && self.timeout >= least
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    fn sm() -> BtSm {
        BtSm::new(RegLayout::DEFAULT, BtTiming::LINUX)
    }

    #[test]
    fn framing_and_seq() {
        let mut b = sm();
        assert_eq!(b.start(&[1]), Err(StartError::TooShort));
        assert_eq!(b.start(&[0x18, 0x01]), Ok(()));
        assert_eq!(&b.write_data[..4], &[3, 0x18, 0, 0x01]);
        assert_eq!(b.write_count, 4);
        assert_eq!(b.seq(), 1);
        assert_eq!(b.start(&[0x18, 0x01]), Err(StartError::NotIdle));
        // The pre-forced result is an unspecified error for this command.
        let mut out = [0u8; 8];
        assert_eq!(b.take_result(&mut out), 3);
        assert_eq!(&out[..3], &[0x1c, 0x01, 0xff]);
        let mut b = sm();
        b.state = BtState::LongBusy;
        assert_eq!(b.start(&[0x18, 0x01]), Err(StartError::Busy));
    }

    #[test]
    fn write_sequence_is_linux_order() {
        let m = ArrayMmio::<1>::new();
        let mut b = sm();
        b.start(&[0x18, 0x36]).unwrap();
        assert_eq!(b.event(&m, 0), SmResult::CallWithoutDelay);
        assert_eq!(b.state(), BtState::WriteBytes);
        assert_eq!(b.event(&m, 0), SmResult::CallWithoutDelay);
        assert_eq!(b.state(), BtState::WriteConsume);
        // The last control write was H2B_ATN, the last data byte the command.
        assert_eq!(m.read8(0), BT_H2B_ATN);
        assert_eq!(m.read8(1), 0x36);
        // Status zero: consumed, then wait for B2H_ATN.
        m.set_word(0, 0);
        assert_eq!(b.event(&m, 0), SmResult::CallWithoutDelay);
        assert_eq!(b.state(), BtState::ReadWait);
        assert_eq!(b.event(&m, 100), SmResult::CallWithDelay);
        // 5 s without a response: a retry is scheduled.
        assert_eq!(b.event(&m, 5_000_000), SmResult::CallWithoutDelay);
        assert_eq!(b.state(), BtState::Restart);
        assert_eq!(
            b.take_warning(),
            Some(Warning::BtTimeout { retries_left: 1 })
        );
    }

    #[test]
    fn presence() {
        let m = ArrayMmio::<1>::new();
        assert!(sm().detect(&m));
        m.set_word(0, 0x00ff_00ff);
        assert!(!sm().detect(&m));
        m.set_word(0, 0x00ff_0000);
        assert!(sm().detect(&m));
    }
}

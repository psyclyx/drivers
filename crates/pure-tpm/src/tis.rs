//! The TIS / PTP FIFO interface (`tpm_tis_core.c`): locality handshake on
//! `TPM_ACCESS`, the `TPM_STS` protocol (`commandReady`, `dataExpect`,
//! `dataAvail`, `stsValid`, burst count), the byte FIFO.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Tis::new`] | nothing (reads happen in `init`) |
//! | [`Tis::init`] | `tpm_tis_core_init` up to `tpm2_probe`: `TPM_DID_VID`, vendor flags, `wait_startup`, `TPM_INT_ENABLE`/`TPM_INTF_CAPS`, the interrupt mask written with `GLOBAL_INT_ENABLE` clear, `TPM_RID` |
//! | [`Tis::after_probe`] | `probe_itpm` |
//! | [`Tis::request_locality`], [`relinquish_locality`](Tis::relinquish_locality) | `__tpm_tis_request_locality` / `__tpm_tis_relinquish_locality` |
//! | [`Tis::status`], [`ready`](Tis::ready) | `tpm_tis_status`, `tpm_tis_ready` |
//! | [`Tis::burst_count`] | `get_burstcount` |
//! | [`Tis::send`] | `tpm_tis_send_main` → `tpm_tis_send_data` (`TPM_RETRY` loop) + `TPM_STS_GO` |
//! | [`Tis::recv`] | `tpm_tis_recv` → `tpm_tis_try_recv` → `recv_data` (`TPM_RETRY` loop with `TPM_STS_RESPONSE_RETRY`) |
//! | [`Tis::write_fifo`], [`read_fifo`](Tis::read_fifo) | `tpm_tis_write_bytes` / `tpm_tis_read_bytes` in `TPM_TIS_PHYS_8` mode |
//!
//! Interrupts are not used (Linux falls back to polling when the probe
//! IRQ does not fire; this driver polls from the start and leaves
//! `TPM_GLOBAL_INT_ENABLE` clear).

use core::time::Duration;

use pure_hw::wait::{wait_bit, wait_for};
use pure_hw::{Hal, Mmio, log};

use crate::ctrl::{Interface, Kind, Timeouts};
use crate::error::{BadResponse, Error, Invalid, Io, Result, Wait};
use crate::quirks::{self, DidVid, TisFlags};
use crate::regs::{self, Access, IntEnable, IntfCaps, IntfId, Sts, Sts8};
use crate::wire::header::{HEADER_SIZE, Header};

/// What `init` learned about the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TisInfo {
    /// `TPM_DID_VID`.
    pub did_vid: DidVid,
    /// `TPM_RID`.
    pub rid: u8,
    /// `TPM_INTF_CAPS`.
    pub intf_caps: IntfCaps,
    /// `TPM_INTF_ID` (PTP; all ones on a TIS 1.3 chip).
    pub intf_id: IntfId,
    /// The interrupt mask `init` left in `TPM_INT_ENABLE` (every supported
    /// source, global enable clear).
    pub int_mask: IntEnable,
}

/// The FIFO interface over one register region.
pub struct Tis<M: Mmio> {
    regs: M,
    /// `priv->locality`: the locality the status and FIFO registers are
    /// addressed through.
    locality: u8,
    flags: TisFlags,
    info: TisInfo,
    /// `TPM_CHIP_FLAG_TPM2`: picks timeout A over D for the burst count.
    tpm2: bool,
    /// `priv->timeout_min/max`.
    poll: (Duration, Duration),
    retries: u32,
}

impl<M: Mmio> Tis<M> {
    /// Attach to the register region; reads nothing.
    #[must_use]
    pub const fn new(regs: M) -> Self {
        Self {
            regs,
            locality: 0,
            flags: TisFlags::NONE,
            info: TisInfo {
                did_vid: DidVid(0),
                rid: 0,
                intf_caps: IntfCaps(0),
                intf_id: IntfId(0),
                int_mask: IntEnable(0),
            },
            tpm2: false,
            poll: (Duration::from_micros(100), Duration::from_micros(500)),
            retries: crate::ctrl::RETRY,
        }
    }
    /// [`new`](Self::new) with flags set from the start (the `itpm` module
    /// parameter: `TPM_TIS_ITPM_WORKAROUND`).
    #[must_use]
    pub const fn with_flags(mut self, flags: TisFlags) -> Self {
        self.flags = flags;
        self
    }
    /// The register region.
    #[inline]
    #[must_use]
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The flags in force.
    #[inline]
    #[must_use]
    pub const fn flags(&self) -> TisFlags {
        self.flags
    }
    /// What `init` found.
    #[inline]
    #[must_use]
    pub const fn info(&self) -> &TisInfo {
        &self.info
    }
    /// The locality the registers are addressed through.
    #[inline]
    #[must_use]
    pub const fn locality(&self) -> u8 {
        self.locality
    }
    /// Tell the interface the chip is TPM 2.0 (burst-count waits use
    /// timeout A rather than D). The controller does this after `probe`.
    pub const fn set_tpm2(&mut self, tpm2: bool) {
        self.tpm2 = tpm2;
    }

    // -- sync data path -----------------------------------------------------

    /// One `TPM_STS` byte read, filtered as `tpm_tis_status` does: zero if
    /// the must-be-zero bits are set.
    #[inline]
    #[must_use]
    pub fn status(&self) -> u8 {
        let s: Sts8 = self.regs.read(regs::tpm_sts8(self.locality));
        s.filtered()
    }
    /// One `TPM_STS` dword read: the burst count, without waiting.
    #[inline]
    #[must_use]
    pub fn burst_count_now(&self) -> u16 {
        let s: Sts = self.regs.read(regs::tpm_sts(self.locality));
        s.burst_count()
    }
    /// `tpm_tis_ready`: write `commandReady`, aborting any command.
    #[inline]
    pub fn ready(&self) {
        self.regs.write(
            regs::tpm_sts8(self.locality),
            Sts8(Sts8::COMMAND_READY.mask()),
        );
    }
    /// `TPM_STS_GO`: start executing the command in the FIFO.
    #[inline]
    pub fn go(&self) {
        self.regs
            .write(regs::tpm_sts8(self.locality), Sts8(Sts8::GO.mask()));
    }
    /// `tpm_tis_write_bytes(TPM_DATA_FIFO)`: push `src` into the FIFO,
    /// byte-wise. The caller has checked the burst count.
    #[inline]
    pub fn write_fifo(&self, src: &[u8]) {
        let fifo = regs::tpm_data_fifo(self.locality);
        for &b in src {
            self.regs.write(fifo, b);
        }
    }
    /// `tpm_tis_read_bytes(TPM_DATA_FIFO)`: pop `dst.len()` bytes from the
    /// FIFO, byte-wise.
    #[inline]
    pub fn read_fifo(&self, dst: &mut [u8]) {
        let fifo = regs::tpm_data_fifo(self.locality);
        for b in dst {
            *b = self.regs.read(fifo);
        }
    }
    /// `check_locality`: is `l` active, valid and without a pending request?
    #[inline]
    #[must_use]
    pub fn check_locality(&self, l: u8) -> bool {
        let a: Access = self.regs.read(regs::tpm_access(l));
        a.is_active()
    }
    /// `TPM_INT_STATUS` (for a caller's interrupt handler).
    #[inline]
    #[must_use]
    pub fn int_status(&self) -> u32 {
        self.regs.read(regs::tpm_int_status(self.locality))
    }
    /// `TPM_INT_STATUS` write-one-to-clear (`tis_int_handler`).
    #[inline]
    pub fn ack_int(&self, bits: u32) {
        self.regs.write(regs::tpm_int_status(self.locality), bits);
    }

    // -- waits --------------------------------------------------------------

    /// `wait_startup`: `TPM_ACCESS(l).tpmRegValidSts` within timeout A.
    pub async fn wait_startup<H: Hal>(&self, hal: &H, t: &Timeouts, l: u8) -> Result<()> {
        wait_bit(
            hal,
            &self.regs,
            regs::tpm_access(l),
            Access::VALID,
            true,
            t.timeout_a,
            t.startup_poll,
        )
        .await
        .map(|_| ())
        .map_err(|e| Error::from_wait(Wait::AccessValid, e))
    }

    /// `wait_for_tpm_stat` without interrupts: poll the status byte every
    /// `timeout_max` until `mask` is set, for `timeout`. With
    /// `check_cancel`, a cancelled command is `Error::Canceled`.
    async fn wait_for_stat<H: Hal>(
        &self,
        hal: &H,
        mask: u8,
        timeout: Duration,
        what: Wait,
        check_cancel: bool,
    ) -> Result<()> {
        let probe = || {
            let raw: Sts8 = self.regs.read(regs::tpm_sts8(self.locality));
            if raw.is_all_ones() && self.is_gone() {
                return Some(Err(Error::ControllerGone));
            }
            let status = raw.filtered();
            if status & mask == mask {
                return Some(Ok(()));
            }
            if check_cancel && self.req_canceled(status) {
                return Some(Err(Error::Canceled));
            }
            None
        };
        match wait_for(hal, timeout, self.poll.1, probe).await {
            Ok(r) => r,
            Err(timeout) => Err(Error::timed_out(what, timeout)),
        }
    }

    /// `get_burstcount`: a non-zero burst count within timeout A (TPM 2.0)
    /// or D (TPM 1.2), polled every `TPM_TIMEOUT_USECS_MAX`.
    pub async fn burst_count<H: Hal>(&self, hal: &H, t: &Timeouts) -> Result<u16> {
        let bound = if self.tpm2 { t.timeout_a } else { t.timeout_d };
        let probe = || {
            let s: Sts = self.regs.read(regs::tpm_sts(self.locality));
            if s.is_all_ones() {
                return Some(Err(Error::ControllerGone));
            }
            let n = s.burst_count();
            (n != 0).then_some(Ok(n))
        };
        match wait_for(hal, bound, t.stat_poll_max, probe).await {
            Ok(r) => r,
            Err(timeout) => Err(Error::timed_out(Wait::BurstCount, timeout)),
        }
    }

    /// `tpm_tis_send_data`: the command bytes into the FIFO under the
    /// burst count, checking `dataExpect` the way Linux does (unless
    /// `ITPM_WORKAROUND`). Does not write `GO`. On any error the TPM is
    /// returned to ready.
    pub async fn send_data<H: Hal>(&self, hal: &H, t: &Timeouts, buf: &[u8]) -> Result<()> {
        let r = self.send_data_inner(hal, t, buf).await;
        if r.is_err() {
            self.ready();
        }
        r
    }

    async fn send_data_inner<H: Hal>(&self, hal: &H, t: &Timeouts, buf: &[u8]) -> Result<()> {
        if buf.is_empty() {
            return Err(Invalid::CommandLength(0).into());
        }
        let itpm = self.flags.contains(TisFlags::ITPM_WORKAROUND);
        if self.status() & Sts8::COMMAND_READY.mask() == 0 {
            self.ready();
            self.wait_for_stat(
                hal,
                Sts8::COMMAND_READY.mask(),
                t.timeout_b,
                Wait::CommandReady,
                false,
            )
            .await?;
        }
        let len = buf.len();
        let mut count = 0usize;
        while count < len - 1 {
            let burst = usize::from(self.burst_count(hal, t).await?);
            let n = burst.min(len - count - 1);
            self.write_fifo(&buf[count..count + n]);
            count += n;
            self.wait_sts_valid(hal, t).await?;
            if !itpm && self.status() & Sts8::DATA_EXPECT.mask() == 0 {
                log!(
                    hal,
                    Error,
                    "tpm: TPM_STS_DATA_EXPECT should be set. sts = {:#010x}",
                    self.status()
                );
                return Err(Io::DataExpectClear.into());
            }
        }
        // Write the last byte.
        self.write_fifo(&buf[count..=count]);
        self.wait_sts_valid(hal, t).await?;
        if !itpm && self.status() & Sts8::DATA_EXPECT.mask() != 0 {
            log!(
                hal,
                Error,
                "tpm: TPM_STS_DATA_EXPECT should be unset. sts = {:#010x}",
                self.status()
            );
            return Err(Io::DataExpectSet.into());
        }
        Ok(())
    }

    /// `stsValid` within timeout C; on Infineon (`STATUS_VALID_RETRY`) a
    /// timeout is the retryable `-EAGAIN`, reported as `Io::RetriesExhausted`
    /// only once the retries run out in [`send`](Self::send).
    async fn wait_sts_valid<H: Hal>(&self, hal: &H, t: &Timeouts) -> Result<()> {
        self.wait_for_stat(hal, Sts8::VALID.mask(), t.timeout_c, Wait::StsValid, false)
            .await
    }

    /// Is `e` what `tpm_tis_send_main` retries (`-EAGAIN`, `-EIO`)?
    fn send_retryable(&self, e: &Error) -> bool {
        match e {
            Error::Io(Io::DataExpectClear | Io::DataExpectSet) => true,
            Error::Timeout {
                waiting_for: Wait::StsValid,
                ..
            } => self.flags.contains(TisFlags::STATUS_VALID_RETRY),
            _ => false,
        }
    }

    /// `recv_data`: `count` response bytes out of the FIFO under the burst
    /// count, each chunk after `dataAvail | stsValid` within timeout C.
    async fn recv_data<H: Hal>(&self, hal: &H, t: &Timeouts, buf: &mut [u8]) -> Result<()> {
        let mut size = 0usize;
        while size < buf.len() {
            self.wait_for_stat(
                hal,
                Sts8::DATA_AVAIL.mask() | Sts8::VALID.mask(),
                t.timeout_c,
                Wait::DataAvail,
                true,
            )
            .await?;
            let burst = usize::from(self.burst_count(hal, t).await?);
            let n = burst.min(buf.len() - size);
            self.read_fifo(&mut buf[size..size + n]);
            size += n;
        }
        Ok(())
    }

    /// `tpm_tis_try_recv`: header, length check, body, then `stsValid`
    /// with no `dataAvail` left.
    async fn try_recv<H: Hal>(&self, hal: &H, t: &Timeouts, buf: &mut [u8]) -> Result<usize> {
        self.recv_data(hal, t, &mut buf[..HEADER_SIZE]).await?;
        let expected = Header::parse(buf).ok_or(BadResponse::ShortHeader)?.length;
        if expected as usize > buf.len() || (expected as usize) < HEADER_SIZE {
            return Err(BadResponse::BadLength {
                claimed: expected,
                have: buf.len(),
            }
            .into());
        }
        self.recv_data(hal, t, &mut buf[HEADER_SIZE..expected as usize])
            .await?;
        self.wait_sts_valid(hal, t).await?;
        if self.status() & Sts8::DATA_AVAIL.mask() != 0 {
            log!(hal, Error, "tpm: Error left over data");
            return Err(Io::LeftoverData.into());
        }
        Ok(expected as usize)
    }
}

impl<M: Mmio> Interface for Tis<M> {
    fn kind(&self) -> Kind {
        Kind::Tis
    }
    #[inline]
    fn is_gone(&self) -> bool {
        DidVid(self.regs.read(regs::tpm_did_vid(0))).is_gone()
    }
    #[inline]
    fn status(&self) -> u8 {
        Tis::status(self)
    }
    #[inline]
    fn completed(&self, status: u8) -> bool {
        status & Sts8::REQ_COMPLETE == Sts8::REQ_COMPLETE
    }
    #[inline]
    fn req_canceled(&self, status: u8) -> bool {
        quirks::req_canceled(self.info.did_vid.vendor(), self.flags, status)
    }
    #[inline]
    fn cancel(&self) {
        self.ready();
    }

    /// `tpm_tis_core_init` before `tpm2_probe`.
    async fn init<H: Hal>(&mut self, hal: &H, t: &Timeouts) -> Result<()> {
        let did_vid = DidVid(self.regs.read(regs::tpm_did_vid(0)));
        if did_vid.is_gone() {
            return Err(Error::ControllerGone);
        }
        self.info.did_vid = did_vid;
        self.flags |= quirks::tis_flags(did_vid);
        self.poll = quirks::atml_stat_poll_range(did_vid, self.tpm2)
            .unwrap_or((t.stat_poll_min, t.stat_poll_max));
        self.wait_startup(hal, t, 0).await?;
        // "Take control of the TPM's interrupt hardware and shut it off."
        let intmask: IntEnable = self.regs.read(regs::tpm_int_enable(self.locality));
        let intfcaps: IntfCaps = self.regs.read(regs::tpm_intf_caps(self.locality));
        log!(
            hal,
            Debug,
            "tpm: TPM interface capabilities ({:#x})",
            intfcaps.0
        );
        let intmask =
            IntEnable(intmask.0 | intfcaps.int_mask().0).without(IntEnable::GLOBAL_INT_ENABLE);
        self.request_locality(hal, t, 0).await?;
        self.regs
            .write(regs::tpm_int_enable(self.locality), intmask);
        self.relinquish_locality(hal, t, 0).await?;
        self.info.intf_caps = intfcaps;
        self.info.int_mask = intmask;
        self.info.intf_id = self.regs.read(regs::tpm_intf_id(0));
        self.info.rid = self.regs.read(regs::tpm_rid(0));
        log!(
            hal,
            Info,
            "tpm: TPM ({did_vid}, rev-id {}) {:?}",
            self.info.rid,
            intfcaps.interface_version()
        );
        Ok(())
    }

    /// `probe_itpm`: on an Intel chip, send (without `GO`) a TPM 1.2
    /// `GetTicks`; if the `dataExpect` checks fail, set
    /// `ITPM_WORKAROUND` and try again.
    async fn after_probe<H: Hal>(&mut self, hal: &H, t: &Timeouts) -> Result<()> {
        self.tpm2 = true;
        if self.flags.contains(TisFlags::ITPM_WORKAROUND) {
            return Ok(());
        }
        if self.info.did_vid.vendor() != regs::vid::INTEL {
            return Ok(());
        }
        self.request_locality(hal, t, 0).await?;
        let cmd = crate::wire::cmd::CMD_GETTICKS;
        let mut r = self.send_data(hal, t, &cmd).await;
        if r.is_err() {
            self.ready();
            self.flags |= TisFlags::ITPM_WORKAROUND;
            r = self.send_data(hal, t, &cmd).await;
            if r.is_ok() {
                log!(hal, Info, "tpm: Detected an iTPM.");
            } else {
                self.flags = self.flags.without(TisFlags::ITPM_WORKAROUND);
            }
        }
        self.ready();
        self.relinquish_locality(hal, t, self.locality).await?;
        r
    }

    /// `__tpm_tis_request_locality`: `requestUse`, then poll
    /// `check_locality` every `TPM_TIMEOUT` for timeout A.
    async fn request_locality<H: Hal>(&mut self, hal: &H, t: &Timeouts, l: u8) -> Result<()> {
        if l > regs::MAX_LOCALITY {
            return Err(Invalid::Locality(l).into());
        }
        if self.check_locality(l) {
            self.locality = l;
            return Ok(());
        }
        self.regs
            .write(regs::tpm_access(l), Access(Access::REQUEST_USE.mask()));
        let probe = || {
            let a: Access = self.regs.read(regs::tpm_access(l));
            if a.is_all_ones() {
                return Some(Err(Error::ControllerGone));
            }
            a.is_active().then_some(Ok(()))
        };
        match wait_for(hal, t.timeout_a, t.startup_poll, probe).await {
            Ok(r) => r?,
            Err(timeout) => {
                return Err(Error::timed_out(Wait::Locality { locality: l }, timeout));
            }
        }
        self.locality = l;
        Ok(())
    }

    /// `__tpm_tis_relinquish_locality`: write `activeLocality`; settle on
    /// Winbond 0x00FE.
    async fn relinquish_locality<H: Hal>(&mut self, hal: &H, t: &Timeouts, l: u8) -> Result<()> {
        self.regs
            .write(regs::tpm_access(l), Access(Access::ACTIVE_LOCALITY.mask()));
        if self.flags.contains(TisFlags::SETTLE_AFTER_RELINQUISH) {
            hal.sleep(t.startup_poll).await;
        }
        Ok(())
    }

    /// `tpm_tis_send_main` (polling): `send_data` up to `TPM_RETRY` times
    /// on a recoverable error, then `TPM_STS_GO`.
    async fn send<H: Hal>(&mut self, hal: &H, t: &Timeouts, cmd: &[u8]) -> Result<()> {
        let mut last = Ok(());
        for _ in 0..self.retries {
            match self.send_data(hal, t, cmd).await {
                Ok(()) => {
                    last = Ok(());
                    break;
                }
                Err(e) if self.send_retryable(&e) => {
                    last = Err(e);
                    hal.sleep(self.poll.1).await;
                }
                Err(e) => {
                    self.ready();
                    return Err(e);
                }
            }
        }
        if last.is_err() {
            log!(
                hal,
                Error,
                "tpm: Exhausted {} tpm_tis_send_data retries",
                self.retries
            );
            self.ready();
            return Err(Io::RetriesExhausted.into());
        }
        self.go();
        Ok(())
    }

    /// `tpm_tis_recv`: `try_recv` up to `TPM_RETRY` times, asking the TPM
    /// to resend (`TPM_STS_RESPONSE_RETRY`) after a data error, then
    /// `commandReady`.
    async fn recv<H: Hal>(&mut self, hal: &H, t: &Timeouts, buf: &mut [u8]) -> Result<usize> {
        if buf.len() < HEADER_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: HEADER_SIZE,
                have: buf.len(),
            }
            .into());
        }
        let mut r = Err(Io::RetriesExhausted.into());
        for _ in 0..self.retries {
            r = self.try_recv(hal, t, buf).await;
            match r {
                Err(
                    Error::BadResponse(BadResponse::BadLength { .. }) | Error::Io(Io::LeftoverData),
                ) => {
                    // "Data transfer errors, indicated by EIO, can be
                    // recovered by rereading the response."
                    self.regs.write(
                        regs::tpm_sts8(self.locality),
                        Sts8(Sts8::RESPONSE_RETRY.mask()),
                    );
                }
                _ => break,
            }
        }
        self.ready();
        r
    }
}

impl<M: Mmio> Tis<M> {
    /// `tpm_tis_send_main`'s `-EAGAIN` test, exposed for tests.
    #[doc(hidden)]
    pub fn is_send_retryable(&self, e: &Error) -> bool {
        self.send_retryable(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::ArrayMmio;

    #[test]
    fn fifo_and_status_are_plain_accesses() {
        let m = ArrayMmio::<0x1400>::new();
        let tis = Tis::new(&m);
        m.set_word(0x18, 0x0000_2080); // valid, burst count 32
        assert_eq!(tis.status(), 0x80);
        assert_eq!(tis.burst_count_now(), 32);
        m.set_word(0x18, 0x0000_00a3); // GO + RESPONSE_RETRY + bit 0 set: invalid
        assert_eq!(tis.status(), 0);
        tis.write_fifo(&[0xab, 0xcd]);
        assert_eq!(m.word(0x24) & 0xff, 0xcd);
        let mut out = [0u8; 2];
        tis.read_fifo(&mut out);
        assert_eq!(out, [0xcd, 0xcd]);
        tis.ready();
        assert_eq!(m.word(0x18) & 0xff, 0x40);
        tis.go();
        assert_eq!(m.word(0x18) & 0xff, 0x20);
        m.set_word(0x1000, 0xa0);
        assert!(tis.check_locality(1));
        assert!(!tis.check_locality(0));
        assert!(Interface::completed(&tis, 0x90));
        assert!(!Interface::completed(&tis, 0x80));
        assert_eq!(tis.locality(), 0);
        assert!(!tis.is_gone());
        m.set_word(0xf00, u32::MAX);
        assert!(tis.is_gone());
    }
}

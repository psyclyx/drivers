//! The TIS / PTP FIFO interface (`tpm_tis_core.c`): locality handshake on
//! `TPM_ACCESS`, the `TPM_STS` protocol (`commandReady`, `dataExpect`,
//! `dataAvail`, `stsValid`, burst count), the byte FIFO.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Tis::new`] | nothing (reads happen in `init`) |
//! | [`Tis::init`] | `tpm_tis_core_init` up to `tpm2_probe`: `TPM_DID_VID`, vendor flags, `wait_startup`, `TPM_INT_ENABLE`/`TPM_INTF_CAPS`, the interrupt mask written with `GLOBAL_INT_ENABLE` clear, `TPM_RID` |
//! | [`Tis::after_identify`] | `probe_itpm` |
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

use hw::{Barrier, Bound, Diag, Mmio, Sleep, log, wait};

use crate::ctrl::{Config, Interface, Kind};
use crate::error::{BadResponse, Error, Fault, Invalid, Io, Result, Wait};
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
    /// Flags the caller forced (the `itpm` module parameter).
    forced: TisFlags,
    /// The flags in force: `forced` plus the `TPM_DID_VID` table, resolved
    /// once by `init` and not changed after.
    flags: TisFlags,
    /// `probe_itpm` found an iTPM that needs `ITPM_WORKAROUND`: observed,
    /// not configured.
    itpm_detected: bool,
    info: TisInfo,
    /// `TPM_CHIP_FLAG_TPM2`: picks timeout A over D for the burst count.
    tpm2: bool,
    /// `priv->timeout_max` when a vendor quirk sets it (Atmel 1.2);
    /// otherwise `Timeouts::stat_poll`.
    poll: Option<Duration>,
}

impl<M: Mmio> Tis<M> {
    /// Attach to the register region; reads nothing.
    #[must_use]
    pub const fn new(regs: M) -> Self {
        Self {
            regs,
            locality: 0,
            forced: TisFlags::NONE,
            flags: TisFlags::NONE,
            itpm_detected: false,
            info: TisInfo {
                did_vid: DidVid(0),
                rid: 0,
                intf_caps: IntfCaps(0),
                intf_id: IntfId(0),
                int_mask: IntEnable(0),
            },
            tpm2: false,
            poll: None,
        }
    }
    /// [`new`](Self::new) with flags set from the start (the `itpm` module
    /// parameter: `TPM_TIS_ITPM_WORKAROUND`).
    #[must_use]
    pub const fn with_flags(mut self, flags: TisFlags) -> Self {
        self.forced = flags;
        self.flags = flags;
        self
    }
    /// The register region.
    #[inline]
    #[must_use]
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The flags in force (forced plus the vendor table).
    #[inline]
    #[must_use]
    pub const fn flags(&self) -> TisFlags {
        self.flags
    }
    /// Did `probe_itpm` detect an iTPM (`ITPM_WORKAROUND` on at run time)?
    #[inline]
    #[must_use]
    pub const fn itpm_detected(&self) -> bool {
        self.itpm_detected
    }
    /// Is the iTPM workaround in effect, forced or detected?
    #[inline]
    fn itpm(&self) -> bool {
        self.itpm_detected || self.flags.contains(TisFlags::ITPM_WORKAROUND)
    }
    /// The status poll interval (`priv->timeout_max`).
    #[inline]
    fn stat_poll(&self, cfg: &Config) -> Duration {
        self.poll.unwrap_or(cfg.timeouts.stat_poll)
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
    pub async fn wait_startup<H: Sleep + Diag>(&self, hal: &H, cfg: &Config, l: u8) -> Result<()> {
        let bound = Bound::new(cfg.timeouts.timeout_a, cfg.timeouts.startup_poll);
        let access = regs::tpm_access(l);
        wait::bit(
            hal,
            Wait::AccessValid,
            &self.regs,
            access,
            Access::VALID,
            true,
            bound,
        )
        .await?;
        Ok(())
    }

    /// `wait_for_tpm_stat` without interrupts: poll the status byte every
    /// `timeout_max` until `mask` is set, for `limit`. With
    /// `check_cancel`, a cancelled command is `Error::Device(Fault::Canceled)`.
    async fn wait_for_stat<H: Sleep + Diag>(
        &self,
        hal: &H,
        cfg: &Config,
        mask: u8,
        limit: Duration,
        what: Wait,
        check_cancel: bool,
    ) -> Result<()> {
        let bound = Bound::new(limit, self.stat_poll(cfg));
        wait::until(hal, what, bound, || {
            let raw: Sts8 = self.regs.read(regs::tpm_sts8(self.locality));
            if raw.is_all_ones() && self.is_gone() {
                return Some(Err(Error::Gone));
            }
            let status = raw.filtered();
            if status & mask == mask {
                return Some(Ok(()));
            }
            if check_cancel && self.req_canceled(status) {
                return Some(Err(Fault::Canceled.into()));
            }
            None
        })
        .await?
    }

    /// `get_burstcount`: a non-zero burst count within timeout A (TPM 2.0)
    /// or D (TPM 1.2), polled every `TPM_TIMEOUT_USECS_MAX`.
    pub async fn burst_count<H: Sleep + Diag>(&self, hal: &H, cfg: &Config) -> Result<u16> {
        let t = &cfg.timeouts;
        let limit = if self.tpm2 {
            cfg.timeouts.timeout_a
        } else {
            cfg.timeouts.timeout_d
        };
        wait::until(
            hal,
            Wait::BurstCount,
            Bound::new(limit, t.stat_poll),
            || {
                let s: Sts = self.regs.read(regs::tpm_sts(self.locality));
                if s.is_all_ones() {
                    return Some(Err(Error::Gone));
                }
                let n = s.burst_count();
                (n != 0).then_some(Ok(n))
            },
        )
        .await?
    }

    /// `tpm_tis_send_data`: the command bytes into the FIFO under the
    /// burst count, checking `dataExpect` the way Linux does (unless
    /// `ITPM_WORKAROUND`). Does not write `GO`. On any error the TPM is
    /// returned to ready.
    pub async fn send_data<H: Sleep + Diag>(
        &self,
        hal: &H,
        cfg: &Config,
        buf: &[u8],
    ) -> Result<()> {
        let r = self.send_data_inner(hal, cfg, buf).await;
        if r.is_err() {
            self.ready();
        }
        r
    }

    async fn send_data_inner<H: Sleep + Diag>(
        &self,
        hal: &H,
        cfg: &Config,
        buf: &[u8],
    ) -> Result<()> {
        if buf.is_empty() {
            return Err(Invalid::CommandLength(0).into());
        }
        let itpm = self.itpm();
        if self.status() & Sts8::COMMAND_READY.mask() == 0 {
            self.ready();
            self.wait_for_stat(
                hal,
                cfg,
                Sts8::COMMAND_READY.mask(),
                cfg.timeouts.timeout_b,
                Wait::CommandReady,
                false,
            )
            .await?;
        }
        let len = buf.len();
        let mut count = 0usize;
        while count < len - 1 {
            let burst = usize::from(self.burst_count(hal, cfg).await?);
            let n = burst.min(len - count - 1);
            self.write_fifo(&buf[count..count + n]);
            count += n;
            self.wait_sts_valid(hal, cfg).await?;
            if !itpm && self.status() & Sts8::DATA_EXPECT.mask() == 0 {
                log!(
                    hal,
                    Error,
                    "TPM_STS_DATA_EXPECT should be set. sts = {:#010x}",
                    self.status()
                );
                return Err(Io::DataExpectClear.into());
            }
        }
        // Write the last byte.
        self.write_fifo(&buf[count..=count]);
        self.wait_sts_valid(hal, cfg).await?;
        if !itpm && self.status() & Sts8::DATA_EXPECT.mask() != 0 {
            log!(
                hal,
                Error,
                "TPM_STS_DATA_EXPECT should be unset. sts = {:#010x}",
                self.status()
            );
            return Err(Io::DataExpectSet.into());
        }
        Ok(())
    }

    /// `stsValid` within timeout C; on Infineon (`STATUS_VALID_RETRY`) a
    /// timeout is the retryable `-EAGAIN`, reported as `Io::RetriesExhausted`
    /// only once the retries run out in [`send`](Self::send).
    async fn wait_sts_valid<H: Sleep + Diag>(&self, hal: &H, cfg: &Config) -> Result<()> {
        self.wait_for_stat(
            hal,
            cfg,
            Sts8::VALID.mask(),
            cfg.timeouts.timeout_c,
            Wait::StsValid,
            false,
        )
        .await
    }

    /// Is `e` what `tpm_tis_send_main` retries (`-EAGAIN`, `-EIO`)?
    fn send_retryable(&self, e: &Error) -> bool {
        match e {
            Error::Device(Fault::Io(Io::DataExpectClear | Io::DataExpectSet)) => true,
            Error::Timeout {
                waiting_for: Wait::StsValid,
                ..
            } => self.flags.contains(TisFlags::STATUS_VALID_RETRY),
            _ => false,
        }
    }

    /// `recv_data`: `count` response bytes out of the FIFO under the burst
    /// count, each chunk after `dataAvail | stsValid` within timeout C.
    async fn recv_data<H: Sleep + Diag>(
        &self,
        hal: &H,
        cfg: &Config,
        buf: &mut [u8],
    ) -> Result<()> {
        let mut size = 0usize;
        while size < buf.len() {
            self.wait_for_stat(
                hal,
                cfg,
                Sts8::DATA_AVAIL.mask() | Sts8::VALID.mask(),
                cfg.timeouts.timeout_c,
                Wait::DataAvail,
                true,
            )
            .await?;
            let burst = usize::from(self.burst_count(hal, cfg).await?);
            let n = burst.min(buf.len() - size);
            self.read_fifo(&mut buf[size..size + n]);
            size += n;
        }
        Ok(())
    }

    /// `tpm_tis_try_recv`: header, length check, body, then `stsValid`
    /// with no `dataAvail` left.
    async fn try_recv<H: Sleep + Diag>(
        &self,
        hal: &H,
        cfg: &Config,
        buf: &mut [u8],
    ) -> Result<usize> {
        self.recv_data(hal, cfg, &mut buf[..HEADER_SIZE]).await?;
        let expected = Header::parse(buf).ok_or(BadResponse::ShortHeader)?.length;
        if expected as usize > buf.len() || (expected as usize) < HEADER_SIZE {
            return Err(BadResponse::BadLength {
                claimed: expected,
                have: buf.len(),
            }
            .into());
        }
        self.recv_data(hal, cfg, &mut buf[HEADER_SIZE..expected as usize])
            .await?;
        self.wait_sts_valid(hal, cfg).await?;
        if self.status() & Sts8::DATA_AVAIL.mask() != 0 {
            log!(hal, Error, "Error left over data");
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
    async fn init<H: Sleep + Barrier + Diag>(&mut self, hal: &H, cfg: &Config) -> Result<()> {
        let did_vid = DidVid(self.regs.read(regs::tpm_did_vid(0)));
        if did_vid.is_gone() {
            return Err(Error::Gone);
        }
        self.info.did_vid = did_vid;
        // The vendor table is keyed on what identify read: resolved here, once.
        self.flags = self.forced | quirks::tis_flags(did_vid);
        self.poll = quirks::atml_stat_poll_range(did_vid, self.tpm2).map(|(_, max)| max);
        self.wait_startup(hal, cfg, 0).await?;
        // "Take control of the TPM's interrupt hardware and shut it off."
        let intmask: IntEnable = self.regs.read(regs::tpm_int_enable(self.locality));
        let intfcaps: IntfCaps = self.regs.read(regs::tpm_intf_caps(self.locality));
        log!(hal, Debug, "TPM interface capabilities ({:#x})", intfcaps.0);
        let intmask =
            IntEnable(intmask.0 | intfcaps.int_mask().0).without(IntEnable::GLOBAL_INT_ENABLE);
        self.request_locality(hal, cfg, 0).await?;
        self.regs
            .write(regs::tpm_int_enable(self.locality), intmask);
        self.relinquish_locality(hal, cfg, 0).await?;
        self.info.intf_caps = intfcaps;
        self.info.int_mask = intmask;
        self.info.intf_id = self.regs.read(regs::tpm_intf_id(0));
        self.info.rid = self.regs.read(regs::tpm_rid(0));
        // Nothing above waits after the relinquish, and `TPM_INTF_ID` reads
        // all ones on a live TIS 1.3 chip: `TPM_DID_VID` once more tells a
        // departed chip from those (Linux keeps whatever it read).
        if self.is_gone() {
            return Err(Error::Gone);
        }
        log!(
            hal,
            Info,
            "TPM ({did_vid}, rev-id {}) {:?}",
            self.info.rid,
            intfcaps.interface_version()
        );
        Ok(())
    }

    /// `probe_itpm`: on an Intel chip, send (without `GO`) a TPM 1.2
    /// `GetTicks`; if the `dataExpect` checks fail, set
    /// `ITPM_WORKAROUND` and try again.
    async fn after_identify<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
    ) -> Result<()> {
        self.tpm2 = true;
        if self.itpm() {
            return Ok(());
        }
        if self.info.did_vid.vendor() != regs::vid::INTEL {
            return Ok(());
        }
        self.request_locality(hal, cfg, 0).await?;
        let cmd = crate::wire::cmd::CMD_GETTICKS;
        let mut r = self.send_data(hal, cfg, &cmd).await;
        if r.is_err() {
            self.ready();
            self.itpm_detected = true;
            r = self.send_data(hal, cfg, &cmd).await;
            if r.is_ok() {
                log!(hal, Info, "Detected an iTPM.");
            } else {
                self.itpm_detected = false;
            }
        }
        self.ready();
        self.relinquish_locality(hal, cfg, self.locality).await?;
        r
    }

    /// `__tpm_tis_request_locality`: `requestUse`, then poll
    /// `check_locality` every `TPM_TIMEOUT` for timeout A.
    async fn request_locality<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        l: u8,
    ) -> Result<()> {
        if l > regs::MAX_LOCALITY {
            return Err(Invalid::Locality(l).into());
        }
        if self.check_locality(l) {
            self.locality = l;
            return Ok(());
        }
        self.regs
            .write(regs::tpm_access(l), Access(Access::REQUEST_USE.mask()));
        let bound = Bound::new(cfg.timeouts.timeout_a, cfg.timeouts.startup_poll);
        wait::until(hal, Wait::Locality { locality: l }, bound, || {
            let a: Access = self.regs.read(regs::tpm_access(l));
            if a.is_all_ones() {
                return Some(Err(Error::Gone));
            }
            a.is_active().then_some(Ok(()))
        })
        .await??;
        self.locality = l;
        Ok(())
    }

    /// `__tpm_tis_relinquish_locality`: write `activeLocality`; settle on
    /// Winbond 0x00FE.
    async fn relinquish_locality<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        l: u8,
    ) -> Result<()> {
        self.regs
            .write(regs::tpm_access(l), Access(Access::ACTIVE_LOCALITY.mask()));
        if self.flags.contains(TisFlags::SETTLE_AFTER_RELINQUISH) {
            hal.sleep(cfg.timeouts.startup_poll).await;
        }
        Ok(())
    }

    /// `tpm_tis_send_main` (polling): `send_data` up to `TPM_RETRY` times
    /// on a recoverable error, then `TPM_STS_GO`.
    async fn send<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        cmd: &[u8],
    ) -> Result<()> {
        let mut last = Ok(());
        for _ in 0..cfg.retries.transfer {
            match self.send_data(hal, cfg, cmd).await {
                Ok(()) => {
                    last = Ok(());
                    break;
                }
                Err(e) if self.send_retryable(&e) => {
                    last = Err(e);
                    hal.sleep(self.stat_poll(cfg)).await;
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
                "Exhausted {} tpm_tis_send_data retries",
                cfg.retries.transfer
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
    async fn recv<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        buf: &mut [u8],
    ) -> Result<usize> {
        if buf.len() < HEADER_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: HEADER_SIZE,
                have: buf.len(),
            }
            .into());
        }
        let mut r = Err(Io::RetriesExhausted.into());
        for _ in 0..cfg.retries.transfer {
            r = self.try_recv(hal, cfg, buf).await;
            match r {
                Err(Error::Device(
                    Fault::BadResponse(BadResponse::BadLength { .. }) | Fault::Io(Io::LeftoverData),
                )) => {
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
    use hw::ArrayMmio;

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

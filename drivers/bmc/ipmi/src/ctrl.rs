//! The control path: the `ipmi_si_intf.c` loop that drives a state machine
//! to completion, with Linux's delays, as an `async fn` over the sync
//! [`Interface::step`].
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Interface::new`] | `init_data` + the `detect` all-ones test |
//! | [`Interface::step`] | one `smi_event_handler` → `event(smi, time)` |
//! | [`Interface::exec`] | `start_transaction` + `wait_for_msg_done` / `smi_event_handler` + `get_result` |
//! | [`Interface::transaction`], [`command`](Interface::command) | the same on a framed [`Request`] |
//! | [`Interface::get_device_id`] | `try_get_dev_id` with `GET_DEVICE_ID_MAX_RETRY` |
//! | [`Interface::identify`] | `si_detect` → `handlers->detect` + `try_get_dev_id` |
//! | [`Interface::read_bt_capabilities`] | the second half of `bt_detect` |
//!
//! The state machine never waits; [`exec`](Interface::exec) steps it with
//! the time now and sleeps through [`Sleep::sleep`] for
//! the interval each [`SmResult`] asks for ([`Timeouts::delay`]). A caller
//! with its own timer, poll loop or interrupt does the same with
//! [`Interface::step`] and never holds a future.

use core::time::Duration;

use hw::time::{ms, s, us};
use hw::wait::{Bound, Paced};
use hw::{Diag, Instant, Mmio, Sleep, log};

use crate::bt::{BtSm, BtTiming};
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::kcs::{KcsSm, KcsTiming};
use crate::regs::RegLayout;
use crate::sm::{SmResult, StartError, SystemInterface};
use crate::wire::{
    BtCapabilities, CompletionCode, DeviceId, IPMI_MAX_MSG_LENGTH, Request, Response,
};

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// KCS: how long `IBF` may stay set (`IBF_RETRY_TIMEOUT`, 5 s).
    pub ibf: Duration,
    /// KCS: how long `OBF` may stay clear when a byte is due
    /// (`OBF_RETRY_TIMEOUT`, 5 s).
    pub obf: Duration,
    /// KCS: how long `ERROR0` waits for a stale `OBF` before aborting anyway
    /// (`ERROR0_OBF_WAIT_JIFFIES`, 2 s).
    pub error0_obf_wait: Duration,
    /// BT: request-to-response bound before Get BT Capabilities says
    /// otherwise (`BT_NORMAL_TIMEOUT`, 5 s).
    pub bt_req2rsp: Duration,
    /// BT: hold-off after a warm reset (`BT_RESET_DELAY`, 6 s).
    pub bt_reset_delay: Duration,
    /// Delay for `SI_SM_CALL_WITH_DELAY` (`SI_SHORT_TIMEOUT_USEC`, 250 µs).
    pub short_delay: Duration,
    /// Delay for `SI_SM_CALL_WITH_TICK_DELAY` (`SI_TIMEOUT_TIME_USEC`, 10 ms).
    pub tick: Duration,
    /// How long Linux leaves a hosed interface alone before trying again
    /// (`SI_TIMEOUT_HOSED`, 1 s); exposed for callers that retry.
    pub hosed_backoff: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        ibf: s(5),
        obf: s(5),
        error0_obf_wait: s(2),
        bt_req2rsp: s(5),
        bt_reset_delay: s(6),
        short_delay: us(250),
        tick: ms(10),
        hosed_backoff: s(1),
    };

    /// How long to wait before the next [`step`](Interface::step) after
    /// one returned `r` (`smi_event_handler`'s timer choice): `None` for
    /// "at once" (`SI_SM_CALL_WITHOUT_DELAY`) and for the results that end
    /// a transaction.
    #[must_use]
    pub const fn delay(&self, r: SmResult) -> Option<Duration> {
        match r {
            SmResult::CallWithDelay => Some(self.short_delay),
            SmResult::CallWithTickDelay => Some(self.tick),
            _ => None,
        }
    }
}

/// Every retry count, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// KCS `MAX_ERROR_RETRIES` (2).
    pub kcs_error: u32,
    /// BT `BT_NORMAL_RETRY_LIMIT` (2), until Get BT Capabilities says otherwise.
    pub bt: u8,
    /// `GET_DEVICE_ID_MAX_RETRY` (5): Get Device ID attempts while the BMC
    /// answers a non-zero completion code (it may still be initialising).
    pub device_id: u32,
    /// Consecutive `SI_SM_CALL_WITHOUT_DELAY` steps [`Interface::exec`]
    /// takes before sleeping one `short_delay` anyway, so a machine that
    /// never asks for a delay still lets the transaction bound be checked
    /// (Linux's kipmid `schedule()`s between busy loops; 1024 here).
    pub spins: u32,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        kcs_error: KcsTiming::LINUX.max_error_retries,
        bt: BtTiming::LINUX.retries,
        device_id: 5,
        spins: 1024,
    };
}

/// Caller-supplied configuration: the register geometry `ipmi_si` takes
/// from its `regspacing`/`regsize`/`regshift` parameters (or SMBIOS/ACPI,
/// which are the caller's) and the state machines' constants.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Where the registers sit in the `Mmio` region.
    pub layout: RegLayout,
    /// The retry counts.
    pub retries: Retries,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's constants over the ISA default geometry
    /// (`DEFAULT_REGSPACING`/`DEFAULT_REGSIZE`, no shift).
    pub const LINUX: Self = Self {
        layout: RegLayout::DEFAULT,
        retries: Retries::LINUX,
        timeouts: Timeouts::LINUX,
    };
    /// The configuration for the ISA KCS interface at [`crate::regs::ISA_KCS_PORT`]
    /// (data at `0xca2`, status/command at `0xca3`): byte registers one apart.
    #[must_use]
    pub const fn isa_kcs() -> Self {
        Self::LINUX
    }

    /// The configuration for the ISA BT interface at [`crate::regs::ISA_BT_PORT`]
    /// (control `0xe4`, data `0xe5`, interrupt mask `0xe6`).
    #[must_use]
    pub const fn isa_bt() -> Self {
        Self::LINUX
    }

    /// With another register geometry.
    #[must_use]
    pub const fn with_layout(self, layout: RegLayout) -> Self {
        Self { layout, ..self }
    }

    /// The KCS state machine's timing.
    #[must_use]
    pub fn kcs_timing(&self) -> KcsTiming {
        KcsTiming {
            ibf_retry_us: micros(self.timeouts.ibf),
            obf_retry_us: micros(self.timeouts.obf),
            error0_obf_wait_us: micros(self.timeouts.error0_obf_wait),
            max_error_retries: self.retries.kcs_error,
        }
    }

    /// The BT state machine's timing.
    #[must_use]
    pub fn bt_timing(&self) -> BtTiming {
        BtTiming {
            req2rsp_us: micros(self.timeouts.bt_req2rsp),
            retries: self.retries.bt,
            reset_delay_us: micros(self.timeouts.bt_reset_delay),
        }
    }

    /// The longest a transaction can take before the state machine itself
    /// gives up, computed from the bounds above: KCS retries every one of
    /// its waits `retries.kcs_error` times (`ibf + obf + error0_obf_wait`
    /// each round); BT retries `retries.bt` times, may reset the BMC and
    /// wait `bt_reset_delay`, then runs one more round. The `exec` loop
    /// uses this plus one `bt_req2rsp` of slack as its outer bound, so a
    /// state machine fed a stuck clock still returns.
    #[must_use]
    pub fn transaction_bound(&self) -> Duration {
        let t = &self.timeouts;
        let kcs_round = t.ibf + t.obf + t.error0_obf_wait;
        let kcs = kcs_round * (self.retries.kcs_error + 1);
        let bt = t.bt_req2rsp * (u32::from(self.retries.bt) + 2) + t.bt_reset_delay;
        kcs.max(bt) + t.bt_req2rsp
    }
}

fn micros(d: Duration) -> i64 {
    i64::try_from(d.as_micros()).unwrap_or(i64::MAX)
}

/// One system interface: the register handle, its state machine and the
/// configuration. The unit of exclusive access: one transaction at a time,
/// `&mut self` throughout.
#[derive(Debug)]
pub struct Interface<M, S> {
    regs: M,
    sm: S,
    cfg: Config,
    hosed: bool,
}

impl<M: Mmio> Interface<M, KcsSm> {
    /// Attach to a KCS interface at `regs` (data at offset 0, status/command
    /// at `layout.regspacing`).
    pub fn kcs(regs: M, cfg: Config) -> Result<Self> {
        Self::new(regs, KcsSm::new(cfg.layout, cfg.kcs_timing()), cfg)
    }
}

impl<M: Mmio> Interface<M, BtSm> {
    /// Attach to a BT interface at `regs` (control at 0, data at
    /// `regspacing`, interrupt mask at `2 * regspacing`).
    pub fn bt(regs: M, cfg: Config) -> Result<Self> {
        Self::new(regs, BtSm::new(cfg.layout, cfg.bt_timing()), cfg)
    }

    /// `reset_flags`: clear a stuck `H_BUSY`, reset the write pointer, clear
    /// `SMS_ATN`, pulse `BMC_HWRST`.
    pub fn reset_flags(&mut self) {
        self.sm.reset_flags(&self.regs);
    }

    /// The second half of `bt_detect`: Get BT Interface Capabilities, and
    /// apply its request-to-response time and retry count to the state
    /// machine. On any failure Linux logs "using default values" and
    /// carries on; so does this (the error is returned, the defaults stay).
    pub async fn read_bt_capabilities<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<BtCapabilities> {
        let mut buf = [0u8; 16];
        let data = self
            .command(hal, &Request::GET_BT_CAPABILITIES, &mut buf)
            .await?;
        let caps = BtCapabilities::decode(data).ok_or(Fault::Malformed { len: data.len() })?;
        self.sm.set_capabilities(caps.req2rsp_secs, caps.retries);
        log!(
            hal,
            Info,
            "BT req2rsp={} secs retries={}",
            caps.req2rsp_secs,
            caps.retries
        );
        Ok(caps)
    }
}

impl<M: Mmio, S: SystemInterface> Interface<M, S> {
    /// Attach: validate the geometry and check something answers (a status
    /// register that is not all ones). Writes nothing.
    pub fn new(regs: M, sm: S, cfg: Config) -> Result<Self> {
        if !cfg.layout.is_valid() {
            return Err(Invalid::RegLayout(cfg.layout).into());
        }
        if !sm.detect(&regs) {
            return Err(Error::Gone);
        }
        Ok(Self {
            regs,
            sm,
            cfg,
            hosed: false,
        })
    }

    /// The register handle.
    #[inline]
    pub const fn regs(&self) -> &M {
        &self.regs
    }
    /// The state machine.
    #[inline]
    pub const fn sm(&self) -> &S {
        &self.sm
    }
    /// The state machine, for a caller running its own loop
    /// (`start` + [`step`](Self::step) + `take_result`).
    #[inline]
    pub const fn sm_mut(&mut self) -> &mut S {
        &mut self.sm
    }
    /// The configuration.
    #[inline]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Did the last transaction leave the interface hosed? (Cleared by the
    /// next successful start.)
    #[inline]
    pub const fn is_hosed(&self) -> bool {
        self.hosed
    }

    /// The sync primitive: one `event()` call of the state machine at
    /// `now` (it measures the time since its previous step itself). For a
    /// caller with its own timer, poll loop or interrupt handler: `start` a
    /// transaction on [`sm_mut`](Self::sm_mut), call this whenever
    /// [`Timeouts::delay`] says (or sooner: an early step is harmless),
    /// until [`SmResult::TransactionComplete`], then `take_result`.
    /// [`exec`](Self::exec) is that loop as an `async fn`.
    #[inline]
    pub fn step(&mut self, now: Instant) -> SmResult {
        self.sm.step(&self.regs, now)
    }

    /// Does the status read like an interface (`kcs_detect`/`bt_detect`:
    /// not all ones)? A caller driving [`step`](Self::step) itself checks
    /// this when a step asks for a delay, as [`exec`](Self::exec) does, so
    /// a departed interface is not retried out to the transaction bound.
    #[inline]
    pub fn present(&self) -> bool {
        self.sm.detect(&self.regs)
    }

    /// `init_data`: abandon whatever is in flight and go idle.
    pub fn reset(&mut self) {
        self.sm.reset();
        self.hosed = false;
    }

    /// A failed transaction on an interface whose status reads all ones is
    /// the interface having left the bus, not a protocol fault.
    fn gone_or(&self, e: Error) -> Error {
        if self.present() { e } else { Error::Gone }
    }

    fn drain_warnings<H: Diag + ?Sized>(&mut self, hal: &H) {
        while let Some(w) = self.sm.take_warning() {
            log!(hal, Warn, "{w}");
        }
    }

    /// Run one raw transaction: `request` is `[netfn/lun, cmd, data...]`,
    /// the response (`[netfn/lun, cmd, cc, data...]`) lands in `out`;
    /// returns its length. `start_transaction` + `wait_for_msg_done`.
    pub async fn exec<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        request: &[u8],
        out: &mut [u8],
    ) -> Result<usize> {
        if out.len() < 3 {
            return Err(Invalid::BufferTooSmall {
                need: 3,
                have: out.len(),
            }
            .into());
        }
        let bound = self.cfg.transaction_bound();
        let t = self.cfg.timeouts;
        // One labelled wait for the whole transaction: the state machine
        // picks each sleep (`not_yet_unread_in`), the bound is shared, and
        // it ends in one `Event::Waited`. The pace's own interval is never
        // used.
        let mut w = Paced::start(hal, Wait::Transaction, Bound::new(bound, t.tick));
        // BT `LONG_BUSY` refuses new work until a step sees `B_BUSY` drop;
        // Linux's SI timer keeps calling `event()` meanwhile, so do the same,
        // a tick apart, under the transaction bound.
        loop {
            match self.sm.start(request) {
                Ok(()) => break,
                Err(StartError::Busy) if w.waited() < bound => {
                    self.step(hal.now());
                    self.drain_warnings(hal);
                    if !self.present() {
                        return Err(Error::Gone);
                    }
                    // A tick, cut at the deadline (only past it if the
                    // clock moved since the check above: still busy).
                    if w.not_yet_unread_in(t.tick).await.is_err() {
                        return Err(StartError::Busy.into());
                    }
                }
                Err(e) => return Err(e.into()),
            }
        }
        self.hosed = false;
        let mut spins = 0u32;
        loop {
            let r = self.step(hal.now());
            self.drain_warnings(hal);
            match r {
                // A response read from a departed interface is all ones
                // (`cc` 0xff, "unspecified error"); one status read tells it
                // from a BMC that answered so.
                SmResult::TransactionComplete if !self.present() => {
                    self.sm.reset();
                    return Err(Error::Gone);
                }
                SmResult::TransactionComplete => return Ok(w.ready(self.sm.take_result(out))),
                SmResult::Hosed => {
                    self.hosed = true;
                    return Err(self.gone_or(Fault::Hosed.into()));
                }
                SmResult::Idle | SmResult::Attn => return Err(Fault::UnexpectedIdle.into()),
                // A machine that never asks for a delay still yields now and
                // then, so the outer bound is checked and a simulated clock
                // advances.
                SmResult::CallWithoutDelay if spins < self.cfg.retries.spins => {
                    spins += 1;
                    continue;
                }
                _ => spins = 0,
            }
            // Before every sleep: an interface that left the bus reads all
            // ones, which both machines take for an error state and retry
            // until the transaction bound. Linux spins that out (only
            // `kcs_detect`/`smic_detect` check for `0xff`); one status read
            // per sleep reports it at once.
            if !self.present() {
                self.sm.reset();
                return Err(Error::Gone);
            }
            // The machine's delay (cut at the deadline), or, past the
            // deadline, `Timeout { waiting_for: Transaction }`.
            if let Err(e) = w
                .not_yet_unread_in(t.delay(r).unwrap_or(t.short_delay))
                .await
            {
                self.sm.reset();
                return Err(self.gone_or(e.into()));
            }
        }
    }

    /// Run `req` and decode the response. Fails if the response does not
    /// answer `req`; the completion code is the caller's to check (or use
    /// [`command`](Self::command)).
    pub async fn transaction<'b, H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        req: &Request<'_>,
        buf: &'b mut [u8],
    ) -> Result<Response<'b>> {
        let mut raw = [0u8; IPMI_MAX_MSG_LENGTH];
        let n = req.encode(&mut raw)?;
        let len = self.exec(hal, &raw[..n], buf).await?;
        let rsp = Response::decode(&buf[..len]).ok_or(Fault::Malformed { len })?;
        if !rsp.answers(req) {
            return Err(Fault::UnexpectedResponse {
                netfn: rsp.netfn,
                cmd: rsp.cmd,
            }
            .into());
        }
        Ok(rsp)
    }

    /// [`transaction`](Self::transaction) that also requires success,
    /// returning the response data.
    pub async fn command<'b, H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        req: &Request<'_>,
        buf: &'b mut [u8],
    ) -> Result<&'b [u8]> {
        let rsp = self.transaction(hal, req, buf).await?;
        if !rsp.is_ok() {
            return Err(rsp.completion.into_error(req.cmd));
        }
        Ok(rsp.data)
    }

    /// `try_get_dev_id`: Get Device ID, retried up to
    /// `Config::retries.device_id` times while the BMC answers a non-zero
    /// completion code ("BMC returned 0x%2.2x, retry get bmc device id").
    pub async fn get_device_id<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<DeviceId> {
        let mut buf = [0u8; 32];
        let mut attempt = 0u32;
        loop {
            let rsp = self
                .transaction(hal, &Request::GET_DEVICE_ID, &mut buf)
                .await?;
            if rsp.is_ok() {
                return DeviceId::decode(rsp.data).map_err(|_| {
                    Fault::Malformed {
                        len: rsp.data.len() + 3,
                    }
                    .into()
                });
            }
            attempt += 1;
            if attempt > self.cfg.retries.device_id {
                return Err(rsp.completion.into_error(Request::GET_DEVICE_ID.cmd));
            }
            log!(
                hal,
                Warn,
                "BMC returned {}, retry get bmc device id",
                rsp.completion
            );
        }
    }

    /// `si_detect` + `try_get_dev_id`: is there an IPMI BMC behind these
    /// registers, and what is it? The state machine's `handoff` hook runs
    /// first (BT's `reset_flags`); a hosed first transaction is reported as
    /// [`Unsupported::NotIpmi`].
    pub async fn identify<H: Sleep + Diag + ?Sized>(&mut self, hal: &H) -> Result<DeviceId> {
        if !self.sm.detect(&self.regs) {
            return Err(Error::Gone);
        }
        self.sm.handoff(&self.regs);
        match self.get_device_id(hal).await {
            Err(Error::Device(Fault::Hosed)) => Err(Unsupported::NotIpmi.into()),
            r => r,
        }
    }
}

impl CompletionCode {
    /// The error this crate reports for a failed `cmd`.
    #[must_use]
    pub const fn into_error(self, cmd: u8) -> Error {
        Error::Device(Fault::Completion { cmd, code: self })
    }
}

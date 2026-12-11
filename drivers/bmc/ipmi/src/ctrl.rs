//! The control path: the `ipmi_si_intf.c` loop that drives a state machine
//! to completion, with Linux's delays, as an `async fn`.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Interface::new`] | `init_data` + the `detect` all-ones test |
//! | [`Interface::exec`] | `start_transaction` + `wait_for_msg_done` / `smi_event_handler` + `get_result` |
//! | [`Interface::transaction`], [`command`](Interface::command) | the same on a framed [`Request`] |
//! | [`Interface::get_device_id`] | `try_get_dev_id` with `GET_DEVICE_ID_MAX_RETRY` |
//! | [`Interface::detect`] | `si_detect` → `handlers->detect` + `try_get_dev_id` |
//! | [`Interface::read_bt_capabilities`] | the second half of `bt_detect` |
//!
//! The state machine never waits; this loop sleeps through [`Sleep::sleep`](hw::Sleep::sleep)
//! between steps for the interval each [`SmResult`] asks for, measures
//! the elapsed time on [`Clock::now`](hw::Clock::now) and hands it to the next step as
//! `kcs_event(smi, time)` does.

use core::time::Duration;

use hw::{Hal, Mmio, log};

use crate::bt::{BtSm, BtTiming};
use crate::error::{Error, Invalid, Result, Unsupported, Wait};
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
        ibf: Duration::from_secs(5),
        obf: Duration::from_secs(5),
        error0_obf_wait: Duration::from_secs(2),
        bt_req2rsp: Duration::from_secs(5),
        bt_reset_delay: Duration::from_secs(6),
        short_delay: Duration::from_micros(250),
        tick: Duration::from_millis(10),
        hosed_backoff: Duration::from_secs(1),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Consecutive `SI_SM_CALL_WITHOUT_DELAY` steps [`Interface::exec`] takes
/// before yielding for one `short_delay` (a state machine that never asks
/// for a delay still lets the outer bound be checked).
pub const MAX_SPINS: u32 = 1024;

/// `GET_DEVICE_ID_MAX_RETRY` (`ipmi_si_intf.c`).
pub const GET_DEVICE_ID_MAX_RETRY: u32 = 5;

/// Caller-supplied configuration: the register geometry `ipmi_si` takes
/// from its `regspacing`/`regsize`/`regshift` parameters (or SMBIOS/ACPI,
/// which are the caller's) and the state machines' constants.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Where the registers sit in the `Mmio` region.
    pub layout: RegLayout,
    /// KCS `MAX_ERROR_RETRIES` (2).
    pub kcs_error_retries: u32,
    /// BT `BT_NORMAL_RETRY_LIMIT` (2), until Get BT Capabilities says otherwise.
    pub bt_retries: u8,
    /// `GET_DEVICE_ID_MAX_RETRY` (5): Get Device ID attempts while the BMC
    /// answers a non-zero completion code (it may still be initialising).
    pub device_id_retries: u32,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's constants over the ISA default geometry
    /// (`DEFAULT_REGSPACING`/`DEFAULT_REGSIZE`, no shift).
    pub const LINUX: Self = Self {
        layout: RegLayout::DEFAULT,
        kcs_error_retries: KcsTiming::LINUX.max_error_retries,
        bt_retries: BtTiming::LINUX.retries,
        device_id_retries: GET_DEVICE_ID_MAX_RETRY,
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
            max_error_retries: self.kcs_error_retries,
        }
    }

    /// The BT state machine's timing.
    #[must_use]
    pub fn bt_timing(&self) -> BtTiming {
        BtTiming {
            req2rsp_us: micros(self.timeouts.bt_req2rsp),
            retries: self.bt_retries,
            reset_delay_us: micros(self.timeouts.bt_reset_delay),
        }
    }

    /// The longest a transaction can take before the state machine itself
    /// gives up, computed from the bounds above: KCS retries every one of
    /// its waits `kcs_error_retries` times (`ibf + obf + error0_obf_wait`
    /// each round); BT retries `bt_retries` times, may reset the BMC and
    /// wait `bt_reset_delay`, then runs one more round. The `exec` loop
    /// uses this plus one `bt_req2rsp` of slack as its outer bound, so a
    /// state machine fed a stuck clock still returns.
    #[must_use]
    pub fn transaction_bound(&self) -> Duration {
        let t = &self.timeouts;
        let kcs_round = t.ibf + t.obf + t.error0_obf_wait;
        let kcs = kcs_round * (self.kcs_error_retries + 1);
        let bt = t.bt_req2rsp * (u32::from(self.bt_retries) + 2) + t.bt_reset_delay;
        kcs.max(bt) + t.bt_req2rsp
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::LINUX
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
    pub async fn read_bt_capabilities<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<BtCapabilities> {
        let mut buf = [0u8; 16];
        let data = self
            .command(hal, &Request::GET_BT_CAPABILITIES, &mut buf)
            .await?;
        let caps = BtCapabilities::decode(data).ok_or(Error::Malformed { len: data.len() })?;
        self.sm.set_capabilities(caps.req2rsp_secs, caps.retries);
        log!(
            hal,
            Info,
            "ipmi: bt req2rsp={} secs retries={}",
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
        if !sm.is_present(&regs) {
            return Err(Error::ControllerGone);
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
    /// (`start_transaction` + [`step`](Self::step) + `get_result`).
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

    /// One `event()` call: a step of the state machine, `elapsed_us` after
    /// the previous. For callers with their own polling loop or interrupt
    /// handler; [`exec`](Self::exec) is the loop.
    #[inline]
    pub fn step(&mut self, elapsed_us: u64) -> SmResult {
        self.sm.step(&self.regs, elapsed_us)
    }

    /// `init_data`: abandon whatever is in flight and go idle.
    pub fn reset(&mut self) {
        self.sm.reset();
        self.hosed = false;
    }

    /// A failed transaction on an interface whose status reads all ones is
    /// the interface having left the bus, not a protocol fault.
    fn gone_or(&self, e: Error) -> Error {
        if self.sm.is_present(&self.regs) {
            e
        } else {
            Error::ControllerGone
        }
    }

    fn drain_warnings<H: Hal + ?Sized>(&mut self, hal: &H) {
        while let Some(w) = self.sm.take_warning() {
            log!(hal, Warn, "ipmi: {}: {w}", S::NAME);
        }
    }

    /// Run one raw transaction: `request` is `[netfn/lun, cmd, data...]`,
    /// the response (`[netfn/lun, cmd, cc, data...]`) lands in `out`;
    /// returns its length. `start_transaction` + `wait_for_msg_done`.
    pub async fn exec<H: Hal + ?Sized>(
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
        let start = hal.now();
        let deadline = start + bound;
        let mut last = start;
        // BT `LONG_BUSY` refuses new work until a step sees `B_BUSY` drop;
        // Linux's SI timer keeps calling `event()` meanwhile, so do the same,
        // a tick apart, under the transaction bound.
        while let Err(e) = self.sm.start_transaction(request) {
            if e != StartError::Busy {
                return Err(e.into());
            }
            let elapsed = u64::try_from((hal.now() - last).as_micros()).unwrap_or(u64::MAX);
            last = hal.now();
            self.sm.step(&self.regs, elapsed);
            self.drain_warnings(hal);
            if hal.now() >= deadline {
                return Err(e.into());
            }
            hal.sleep(self.cfg.timeouts.tick).await;
        }
        self.hosed = false;
        let mut elapsed_us = 0u64;
        let mut spins = 0u32;
        loop {
            let r = self.sm.step(&self.regs, elapsed_us);
            self.drain_warnings(hal);
            let delay = match r {
                // A machine that never asks for a delay still yields now and
                // then, so the outer bound is checked and a simulated clock
                // advances.
                SmResult::CallWithoutDelay if spins < MAX_SPINS => {
                    spins += 1;
                    elapsed_us = 0;
                    continue;
                }
                SmResult::CallWithoutDelay | SmResult::CallWithDelay => {
                    self.cfg.timeouts.short_delay
                }
                SmResult::CallWithTickDelay => self.cfg.timeouts.tick,
                SmResult::TransactionComplete => {
                    let n = self.sm.get_result(out);
                    return Ok(n);
                }
                SmResult::Hosed => {
                    self.hosed = true;
                    return Err(self.gone_or(Error::Hosed));
                }
                SmResult::Idle | SmResult::Attn => return Err(Error::UnexpectedIdle),
            };
            spins = 0;
            let now = hal.now();
            if now >= deadline {
                self.sm.reset();
                return Err(self.gone_or(Error::Timeout {
                    waiting_for: Wait::Transaction,
                    timeout: hw::Timeout::new(bound),
                }));
            }
            hal.sleep(delay).await;
            let now = hal.now();
            elapsed_us = u64::try_from((now - last).as_micros()).unwrap_or(u64::MAX);
            last = now;
        }
    }

    /// Run `req` and decode the response. Fails if the response does not
    /// answer `req`; the completion code is the caller's to check (or use
    /// [`command`](Self::command)).
    pub async fn transaction<'b, H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        req: &Request<'_>,
        buf: &'b mut [u8],
    ) -> Result<Response<'b>> {
        let mut raw = [0u8; IPMI_MAX_MSG_LENGTH];
        let n = req.encode(&mut raw)?;
        let len = self.exec(hal, &raw[..n], buf).await?;
        let rsp = Response::decode(&buf[..len]).ok_or(Error::Malformed { len })?;
        if !rsp.answers(req) {
            return Err(Error::UnexpectedResponse {
                netfn: rsp.netfn,
                cmd: rsp.cmd,
            });
        }
        Ok(rsp)
    }

    /// [`transaction`](Self::transaction) that also requires success,
    /// returning the response data.
    pub async fn command<'b, H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        req: &Request<'_>,
        buf: &'b mut [u8],
    ) -> Result<&'b [u8]> {
        let rsp = self.transaction(hal, req, buf).await?;
        if !rsp.is_ok() {
            return Err(Error::Completion {
                cmd: req.cmd,
                code: rsp.completion,
            });
        }
        Ok(rsp.data)
    }

    /// `try_get_dev_id`: Get Device ID, retried up to
    /// `Config::device_id_retries` times while the BMC answers a non-zero
    /// completion code ("BMC returned 0x%2.2x, retry get bmc device id").
    pub async fn get_device_id<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<DeviceId> {
        let mut buf = [0u8; 32];
        let mut attempt = 0u32;
        loop {
            let rsp = self
                .transaction(hal, &Request::GET_DEVICE_ID, &mut buf)
                .await?;
            if rsp.is_ok() {
                return DeviceId::decode(rsp.data).map_err(|_| Error::Malformed {
                    len: rsp.data.len() + 3,
                });
            }
            attempt += 1;
            if attempt > self.cfg.device_id_retries {
                return Err(Error::Completion {
                    cmd: Request::GET_DEVICE_ID.cmd,
                    code: rsp.completion,
                });
            }
            log!(
                hal,
                Warn,
                "ipmi: BMC returned {}, retry get bmc device id",
                rsp.completion
            );
        }
    }

    /// `si_detect` + `try_get_dev_id`: is there an IPMI BMC behind these
    /// registers, and what is it? The state machine's `prepare` hook runs
    /// first (BT's `reset_flags`); a hosed first transaction is reported as
    /// [`Unsupported::NotIpmi`].
    pub async fn detect<H: Hal + ?Sized>(&mut self, hal: &H) -> Result<DeviceId> {
        if !self.sm.is_present(&self.regs) {
            return Err(Error::ControllerGone);
        }
        self.sm.prepare(&self.regs);
        match self.get_device_id(hal).await {
            Err(Error::Hosed) => Err(Unsupported::NotIpmi.into()),
            r => r,
        }
    }
}

impl CompletionCode {
    /// The error this crate reports for a failed `cmd`.
    #[must_use]
    pub const fn into_error(self, cmd: u8) -> Error {
        Error::Completion { cmd, code: self }
    }
}

//! The control path: `tpm_chip_start`/`stop` (locality), `tpm2_probe`,
//! `tpm2_auto_startup`, `tpm_transmit` with Linux's retry policy, and the
//! kernel-internal TPM 2.0 commands (`tpm2-cmd.c`) over whichever register
//! interface the [`Interface`] implementation is.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | `tpmm_chip_alloc` + the `is_gone` read (nothing written) |
//! | [`Controller::init`] | `tpm_tis_core_init` up to `tpm2_probe` / `crb_map_io` (through [`Interface::init`]) |
//! | [`Controller::start`], [`stop`](Controller::stop) | `tpm_chip_start` / `tpm_chip_stop` (`request_locality` with Linux's nesting count, `relinquish_locality`) |
//! | [`Controller::identify`] | `tpm2_probe` (+ `probe_itpm` on TIS) |
//! | [`Controller::auto_startup`] | `tpm2_auto_startup`: `tpm2_get_timeouts`, `tpm2_do_selftest`, `tpm2_startup` on `TPM2_RC_INITIALIZE`, `TPM_PT_TOTAL_COMMANDS` |
//! | [`Controller::get_pcr_allocation`] | `tpm2_get_pcr_allocation` + `tpm2_init_bank_info` |
//! | [`Controller::transmit`] | `tpm_transmit` → `tpm_try_transmit` (`cmd_ready`, `send`, the completion poll under `tpm_calc_ordinal_duration`, `recv`, `go_idle`) |
//! | [`Controller::transmit_cmd`] | `tpm_transmit_cmd` |
//! | [`Controller::get_random`], [`pcr_read`](Controller::pcr_read), [`pcr_extend`](Controller::pcr_extend), [`get_tpm_pt`](Controller::get_tpm_pt), [`self_test`](Controller::self_test), [`startup`](Controller::startup), [`shutdown`](Controller::shutdown) | `tpm2_get_random`, `tpm2_pcr_read`, `tpm2_pcr_extend`, `tpm2_get_tpm_pt`, `tpm2_do_selftest`, `tpm2_startup`, `tpm2_shutdown` |
//!
//! Everything that waits is an `async fn` whose only `Pending` comes from
//! `Hal::sleep`, bounded by [`Timeouts`].

use core::time::Duration;

use hw::time::{ms, us};
use hw::{Barrier, Bound, Diag, Sleep, log, wait};

use crate::error::{BadResponse, Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::wire::alg::{Alg, Digest};
use crate::wire::cmd::{self, MAX_RNG_DATA, PLATFORM_PCR, StartupType, pt};
use crate::wire::duration::{DURATION_LONG_MS, DURATION_SHORT_MS, ordinal_duration};
use crate::wire::header::{HEADER_SIZE, Header};
use crate::wire::rc::Rc;
use crate::wire::resp::{self, Banks};

/// `TPM_BUFSIZE`: the most a command or response may be.
pub const BUFSIZE: usize = 4096;
/// `TPM_MAX_LOCALITY`.
pub const MAX_LOCALITY: u8 = 4;
/// Bytes `tpm_transmit` saves and restores between retries: the header
/// and up to three handles.
const SAVE_SIZE: usize = HEADER_SIZE + 3 * 4;

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values.
///
/// Linux's timeouts A..D are limits shared by waits that poll at different
/// rates (a locality every `TPM_TIMEOUT`, a status byte every
/// `TPM_TIMEOUT_USECS_MAX`), so they stay limits here and each wait pairs
/// one with its poll interval; the waits with one limit and one interval
/// are a [`Bound`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// Timeout A: `TPM_ACCESS.tpmRegValidSts` after power-on, a locality
    /// request, a TPM 2.0 burst count (`TIS_TIMEOUT_A_MAX` = 750 ms at
    /// probe; `TPM2_TIMEOUT_A` = 750 ms after `tpm2_get_timeouts`).
    pub timeout_a: Duration,
    /// Timeout B: `TPM_STS.commandReady` (`TIS_TIMEOUT_B_MAX` = 4000 ms;
    /// `TPM2_TIMEOUT_B` = 4000 ms).
    pub timeout_b: Duration,
    /// Timeout C: `stsValid`, `dataAvail` (`TIS_TIMEOUT_C_MAX` = 750 ms at
    /// probe; `TPM2_TIMEOUT_C` = 200 ms once the chip is known to be 2.0).
    pub timeout_c: Duration,
    /// Timeout D: a TPM 1.2 burst count (`TIS_TIMEOUT_D_MAX` = 750 ms;
    /// `TPM2_TIMEOUT_D` = 30 ms).
    pub timeout_d: Duration,
    /// `TPM2_TIMEOUT_A` (750 ms): what `tpm2_get_timeouts` installs as
    /// timeout A once the chip is known to be TPM 2.0 ([`with_tpm2`](Self::with_tpm2)).
    pub tpm2_timeout_a: Duration,
    /// `TPM2_TIMEOUT_B` (4000 ms).
    pub tpm2_timeout_b: Duration,
    /// `TPM2_TIMEOUT_C` (200 ms).
    pub tpm2_timeout_c: Duration,
    /// `TPM2_TIMEOUT_D` (30 ms).
    pub tpm2_timeout_d: Duration,
    /// Poll interval for `tpmRegValidSts` and locality waits, and the
    /// settle after relinquishing on Winbond 0x00FE (`tpm_msleep(TPM_TIMEOUT)`, 5 ms).
    pub startup_poll: Duration,
    /// The status poll interval and the pause between `TPM_RETRY` sends
    /// (`usleep_range(TPM_TIMEOUT_USECS_MIN, TPM_TIMEOUT_USECS_MAX)`: the
    /// upper end, 500 µs; an Atmel TPM 1.2 overrides it, see
    /// [`atml_stat_poll_range`](crate::quirks::atml_stat_poll_range)).
    pub stat_poll: Duration,
    /// Poll interval of the completion wait in `tpm_try_transmit`
    /// (`tpm_msleep(TPM_TIMEOUT_POLL)`, 1 ms); the limit is the command's
    /// [`response`](Self::response) duration.
    pub transmit_poll: Duration,
    /// First back-off of `tpm_transmit` on `TPM2_RC_RETRY`/`TESTING`
    /// (`TPM2_DURATION_SHORT`, 20 ms); doubles each retry.
    pub retry_delay: Duration,
    /// `tpm_transmit` gives up once the back-off exceeds this
    /// (`TPM2_DURATION_LONG`, 2000 ms).
    pub retry_delay_max: Duration,
    /// Upper bound applied to [`ordinal_duration`] (`Duration::MAX` in
    /// Linux, whose durations are the table's; tests shorten it).
    pub response_cap: Duration,
    /// CRB handshakes (`crb_wait_for_reg_32(.., TPM2_TIMEOUT_C)`, 200 ms:
    /// `goIdle`, `cmdReady`, locality assign/relinquish), polled every
    /// 50 µs (`usleep_range(50, 100)`).
    pub crb: Bound,
}

impl Timeouts {
    /// `tpm_tis_core_init`'s "maximum timeouts", in force until the chip is
    /// known to be TPM 2.0 (`TIS_TIMEOUT_*_MAX`), with the TPM 2.0 retry
    /// policy constants.
    pub const LINUX: Self = Self {
        timeout_a: ms(750),
        timeout_b: ms(4000),
        timeout_c: ms(750),
        timeout_d: ms(750),
        tpm2_timeout_a: ms(750),
        tpm2_timeout_b: ms(4000),
        tpm2_timeout_c: ms(200),
        tpm2_timeout_d: ms(30),
        startup_poll: ms(5),
        stat_poll: us(500),
        transmit_poll: ms(1),
        retry_delay: ms(DURATION_SHORT_MS),
        retry_delay_max: ms(DURATION_LONG_MS),
        response_cap: Duration::MAX,
        crb: Bound::new(ms(200), us(50)),
    };

    /// `tpm2_get_timeouts`: timeouts A..D for a TPM 2.0 chip become the
    /// `tpm2_timeout_*` values (`TPM2_TIMEOUT_A/B/C/D` = 750, 4000, 200,
    /// 30 ms in Linux; a test that shortened them keeps its bounds).
    #[must_use]
    pub const fn with_tpm2(self) -> Self {
        Self {
            timeout_a: self.tpm2_timeout_a,
            timeout_b: self.tpm2_timeout_b,
            timeout_c: self.tpm2_timeout_c,
            timeout_d: self.tpm2_timeout_d,
            ..self
        }
    }

    /// `tpm_calc_ordinal_duration` for `command`, capped by
    /// [`response_cap`](Self::response_cap).
    #[inline]
    #[must_use]
    pub fn response(&self, command: u32) -> Duration {
        ordinal_duration(command).min(self.response_cap)
    }
}

/// How often Linux tries again before giving up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `TPM_RETRY` (50): attempts of a TIS send or receive after a
    /// recoverable transfer error (`tpm_tis_send_main`, `tpm_tis_recv`).
    pub transfer: u32,
    /// `tpm2_get_random`'s extra requests when the TPM returns fewer
    /// bytes than asked (`retries = 5`).
    pub random: u32,
}

impl Retries {
    /// Linux's counts.
    pub const LINUX: Self = Self {
        transfer: 50,
        random: 5,
    };
}

/// Caller-supplied configuration: what Linux decides per chip in
/// `tpm_chip_alloc`/`tpm_tis_core_init`/`crb_acpi_probe`. A TPM is not a
/// PCI function (it is an ACPI `MSFT0101` device or a fixed LPC address),
/// so there is no `for_pci`; [`Config::LINUX`] is the whole default.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The locality the driver uses (`chip->locality`; Linux uses 0).
    pub locality: u8,
    /// Run `tpm2_auto_startup` semantics (`TPM_OPS_AUTO_STARTUP`, set by
    /// both the TIS and the CRB driver).
    pub auto_startup: bool,
    /// Retry counts.
    pub retries: Retries,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults: locality 0, auto startup, `Retries::LINUX`,
    /// `Timeouts::LINUX`.
    pub const LINUX: Self = Self {
        locality: 0,
        auto_startup: true,
        retries: Retries::LINUX,
        timeouts: Timeouts::LINUX,
    };
}

/// Which register interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Kind {
    /// TIS / PTP FIFO (`tpm_tis_core.c`).
    Tis,
    /// Command Response Buffer (`tpm_crb.c`).
    Crb,
}

/// A register interface to a TPM: Linux's `struct tpm_class_ops` as a
/// trait, implemented by [`Tis`](crate::tis::Tis) and
/// [`Crb`](crate::crb::Crb). The [`Controller`] drives the TPM 2.0
/// protocol through it and never touches a register itself.
///
/// The `async fn`s yield only through `Hal::sleep`; no `Send` bound is
/// needed because every driver here runs where the caller puts it (see the
/// crate's concurrency contract).
#[allow(async_fn_in_trait)]
pub trait Interface {
    /// Which interface this is.
    fn kind(&self) -> Kind;
    /// Does the device read as absent (a register of all ones)?
    fn is_gone(&self) -> bool;
    /// `tpm_class_ops.status`: one status read, as Linux's `u8`.
    fn status(&self) -> u8;
    /// `req_complete_mask`/`req_complete_val`: does `status` say the
    /// response is ready?
    fn completed(&self, status: u8) -> bool;
    /// `req_canceled`: does `status` say the command was cancelled?
    fn req_canceled(&self, status: u8) -> bool;
    /// `cancel`: abort the current command.
    fn cancel(&self);

    /// The interface's probe-time handshake before any command
    /// (`tpm_tis_core_init` up to `tpm2_probe`; `crb_map_io`'s wake-up).
    async fn init<H: Sleep + Barrier + Diag>(&mut self, hal: &H, cfg: &Config) -> Result<()>;
    /// What the interface does after the chip answered `tpm2_probe`
    /// (`probe_itpm` on TIS). Default: nothing.
    async fn after_identify<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
    ) -> Result<()> {
        let _ = (hal, cfg);
        Ok(())
    }
    /// `request_locality`.
    async fn request_locality<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        locality: u8,
    ) -> Result<()>;
    /// `relinquish_locality`.
    async fn relinquish_locality<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        locality: u8,
    ) -> Result<()>;
    /// `cmd_ready` (CRB only; TIS has none). Default: nothing.
    async fn cmd_ready<H: Sleep + Barrier + Diag>(&mut self, hal: &H, cfg: &Config) -> Result<()> {
        let _ = (hal, cfg);
        Ok(())
    }
    /// `go_idle` (CRB only). Default: nothing.
    async fn go_idle<H: Sleep + Barrier + Diag>(&mut self, hal: &H, cfg: &Config) -> Result<()> {
        let _ = (hal, cfg);
        Ok(())
    }
    /// `send`: deliver `cmd` and start execution.
    async fn send<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        cmd: &[u8],
    ) -> Result<()>;
    /// `recv`: read the response into `buf`, returning its length.
    async fn recv<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        cfg: &Config,
        buf: &mut [u8],
    ) -> Result<usize>;
}

/// What `tpm2_auto_startup` found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Startup {
    /// `TPM2_Startup(CLEAR)` had to be sent ("starting up the TPM manually").
    pub started_manually: bool,
    /// The chip is in field-upgrade or failure mode
    /// (`TPM_CHIP_FLAG_FIRMWARE_UPGRADE`): `TPM_PT_TOTAL_COMMANDS` was
    /// unavailable; the TPM is registered but mostly unusable.
    pub firmware_upgrade: bool,
    /// `TPM_PT_TOTAL_COMMANDS`, when the chip answered.
    pub total_commands: Option<u32>,
}

/// The TPM: a register interface plus the state Linux keeps in
/// `struct tpm_chip` (locality nesting, TPM 2.0 flag, timeouts, the PCR
/// bank allocation).
///
/// See the [crate docs](crate) for ownership and the concurrency contract.
pub struct Controller<X: Interface> {
    xport: X,
    cfg: Config,
    locality_count: u32,
    tpm2: bool,
    firmware_upgrade: bool,
    banks: Banks,
}

impl<X: Interface> Controller<X> {
    /// Attach: validate the configuration and check the device is on the
    /// bus. Writes nothing.
    pub fn new(xport: X, cfg: Config) -> Result<Self> {
        if cfg.locality > MAX_LOCALITY {
            return Err(Invalid::Locality(cfg.locality).into());
        }
        if xport.is_gone() {
            return Err(Error::Gone);
        }
        Ok(Self {
            xport,
            cfg,
            locality_count: 0,
            tpm2: false,
            firmware_upgrade: false,
            banks: Banks::default(),
        })
    }

    /// The configuration.
    #[inline]
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The wait bounds in force (timeouts A..D change after
    /// [`auto_startup`](Self::auto_startup)).
    #[inline]
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// The register interface.
    #[inline]
    #[must_use]
    pub const fn interface(&self) -> &X {
        &self.xport
    }
    /// The register interface, mutably.
    #[inline]
    pub const fn interface_mut(&mut self) -> &mut X {
        &mut self.xport
    }
    /// Did `tpm2_probe` see TPM 2.0 framing?
    #[inline]
    #[must_use]
    pub const fn is_tpm2(&self) -> bool {
        self.tpm2
    }
    /// `TPM_CHIP_FLAG_FIRMWARE_UPGRADE`.
    #[inline]
    #[must_use]
    pub const fn firmware_upgrade(&self) -> bool {
        self.firmware_upgrade
    }
    /// The PCR banks [`get_pcr_allocation`](Self::get_pcr_allocation) found.
    #[inline]
    #[must_use]
    pub const fn banks(&self) -> &Banks {
        &self.banks
    }
    /// How many `start`s are outstanding (`priv->locality_count`).
    #[inline]
    #[must_use]
    pub const fn locality_count(&self) -> u32 {
        self.locality_count
    }

    /// The interface's probe-time handshake ([`Interface::init`]).
    pub async fn init<H: Sleep + Barrier + Diag>(&mut self, hal: &H) -> Result<()> {
        self.xport.init(hal, &self.cfg).await
    }

    /// `tpm_chip_start` / `tpm_tis_request_locality`: take the locality
    /// (only the first of nested starts touches the device).
    pub async fn start<H: Sleep + Barrier + Diag>(&mut self, hal: &H) -> Result<()> {
        if self.locality_count == 0 {
            self.xport
                .request_locality(hal, &self.cfg, self.cfg.locality)
                .await?;
        }
        self.locality_count += 1;
        Ok(())
    }

    /// `tpm_chip_stop` / `tpm_tis_relinquish_locality`: release the
    /// locality when the last nested start ends.
    pub async fn stop<H: Sleep + Barrier + Diag>(&mut self, hal: &H) -> Result<()> {
        if self.locality_count == 0 {
            return Err(Invalid::NotStarted.into());
        }
        self.locality_count -= 1;
        if self.locality_count == 0 {
            self.xport
                .relinquish_locality(hal, &self.cfg, self.cfg.locality)
                .await?;
        }
        Ok(())
    }

    fn check_started(&self) -> Result<()> {
        if self.locality_count == 0 {
            return Err(Invalid::NotStarted.into());
        }
        Ok(())
    }

    /// `tpm2_probe`: send `GetCapability(TPM_PT_TOTAL_COMMANDS)` and judge
    /// the chip by the response tag. `Err(Unsupported::Tpm1)` for a 1.2
    /// chip. Then [`Interface::after_identify`] (`probe_itpm`).
    pub async fn identify<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
    ) -> Result<()> {
        self.check_started()?;
        cmd::get_tpm_pt(buf, pt::TOTAL_COMMANDS)?;
        // "We ignore TPM return codes on purpose."
        let len = self.transmit(hal, buf).await?;
        let h = Header::parse(&buf[..len]).ok_or(BadResponse::ShortHeader)?;
        if !h.is_tpm2() {
            self.tpm2 = false;
            return Err(Unsupported::Tpm1.into());
        }
        self.tpm2 = true;
        self.xport.after_identify(hal, &self.cfg).await
    }

    /// `tpm2_auto_startup`: `tpm2_get_timeouts`, the self test, a manual
    /// `TPM2_Startup(CLEAR)` if the TPM reports `TPM2_RC_INITIALIZE`, the
    /// self test again, and `TPM_PT_TOTAL_COMMANDS` (whose absence means
    /// field-upgrade mode, not failure).
    pub async fn auto_startup<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
    ) -> Result<Startup> {
        self.check_started()?;
        let mut out = Startup::default();
        // tpm2_get_timeouts
        self.cfg.timeouts = self.cfg.timeouts.with_tpm2();
        let mut rc = self.do_selftest(hal, buf).await?;
        if rc == Rc::INITIALIZE {
            log!(hal, Info, "starting up the TPM manually");
            out.started_manually = true;
            self.startup(hal, buf, StartupType::Clear).await?;
            rc = self.do_selftest(hal, buf).await?;
        }
        if !rc.is_success() {
            return Err(Error::Device(Fault::Rc(rc)));
        }
        // tpm2_get_cc_attrs_tbl's first step; the table itself needs an
        // allocation and is the caller's.
        match self.get_tpm_pt(hal, buf, pt::TOTAL_COMMANDS).await {
            Ok(Some(n)) => out.total_commands = Some(n),
            Ok(None) | Err(Error::Device(Fault::Rc(Rc::UPGRADE | Rc::FAILURE))) => {
                log!(
                    hal,
                    Info,
                    "TPM in field upgrade mode, requires firmware upgrade"
                );
                out.firmware_upgrade = true;
                self.firmware_upgrade = true;
            }
            Err(e) => return Err(e),
        }
        Ok(out)
    }

    /// `tpm2_do_selftest`: a partial then a full `TPM2_SelfTest`;
    /// `TESTING` counts as success, `INITIALIZE` is returned for the
    /// caller to act on.
    async fn do_selftest<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
    ) -> Result<Rc> {
        let mut rc = Rc::SUCCESS;
        for full in [false, true] {
            rc = self.self_test(hal, buf, full).await?;
            if rc == Rc::TESTING {
                rc = Rc::SUCCESS;
            }
            if rc == Rc::INITIALIZE || rc == Rc::SUCCESS {
                return Ok(rc);
            }
        }
        Ok(rc)
    }

    /// `TPM2_SelfTest(full)`: the response code (`TESTING` and
    /// `INITIALIZE` are answers here, not errors).
    pub async fn self_test<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        full: bool,
    ) -> Result<Rc> {
        cmd::self_test(buf, full)?;
        let len = self.transmit(hal, buf).await?;
        Ok(Rc(Header::parse(&buf[..len])
            .ok_or(BadResponse::ShortHeader)?
            .code))
    }

    /// `tpm2_startup`: `TPM2_Startup(su)`.
    pub async fn startup<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        su: StartupType,
    ) -> Result<()> {
        cmd::startup(buf, su)?;
        self.transmit_cmd(hal, buf, 0).await.map(|_| ())
    }

    /// `tpm2_shutdown`: `TPM2_Shutdown(su)` (Linux ignores its result;
    /// this returns it).
    pub async fn shutdown<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        su: StartupType,
    ) -> Result<()> {
        cmd::shutdown(buf, su)?;
        self.transmit_cmd(hal, buf, 0).await.map(|_| ())
    }

    /// `tpm2_get_tpm_pt`: one `TPM_PT_*` property; `Ok(None)` when the TPM
    /// answered an empty list (`-ENODATA`, field upgrade mode).
    pub async fn get_tpm_pt<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        property: u32,
    ) -> Result<Option<u32>> {
        cmd::get_tpm_pt(buf, property)?;
        let len = self.transmit_cmd(hal, buf, 0).await?;
        Ok(resp::tpm_pt(&buf[..len])?.map(|(_, v)| v))
    }

    /// `tpm2_get_pcr_allocation` + `tpm2_init_bank_info`: the allocated
    /// banks, reading PCR 0 of any bank whose algorithm Linux does not know
    /// to learn its digest size. Stored in [`banks`](Self::banks).
    pub async fn get_pcr_allocation<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
    ) -> Result<Banks> {
        cmd::get_pcr_allocation(buf)?;
        let len = self.transmit_cmd(hal, buf, 9).await?;
        let mut banks = resp::pcr_allocation(&buf[..len]).map_err(BadResponse::Allocation)?;
        for i in 0..usize::from(banks.count) {
            if banks.banks[i].digest_size == 0 {
                let alg = banks.banks[i].alg;
                let mut d = Digest::zero(alg);
                let size = self.pcr_read_raw(hal, buf, 0, alg, &mut d).await?;
                banks.banks[i].digest_size = size;
            }
        }
        self.banks = banks;
        Ok(banks)
    }

    /// `tpm2_pcr_read` with a known bank: PCR `pcr` of `digest.alg` into
    /// `digest`; the bank must be allocated and the size must match it.
    pub async fn pcr_read<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        pcr: u32,
        digest: &mut Digest,
    ) -> Result<u16> {
        let Some(bank) = self.banks.find(digest.alg).copied() else {
            return Err(Invalid::Bank(digest.alg).into());
        };
        let alg = digest.alg;
        let size = self.pcr_read_raw(hal, buf, pcr, alg, digest).await?;
        if size != bank.digest_size {
            return Err(BadResponse::DigestSize(size).into());
        }
        Ok(size)
    }

    /// `tpm2_pcr_read` with `digest_size_ptr`: read PCR `pcr` in bank
    /// `alg`, returning whatever digest size the TPM reports.
    async fn pcr_read_raw<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        pcr: u32,
        alg: Alg,
        digest: &mut Digest,
    ) -> Result<u16> {
        if pcr >= PLATFORM_PCR {
            return Err(Invalid::Pcr(pcr).into());
        }
        cmd::pcr_read(buf, pcr, alg)?;
        let len = self.transmit_cmd(hal, buf, 0).await?;
        let bytes = resp::pcr_read(&buf[..len])?;
        if bytes.len() > digest.bytes.len() {
            return Err(BadResponse::DigestSize(bytes.len() as u16).into());
        }
        digest.alg = alg;
        digest.bytes[..bytes.len()].copy_from_slice(bytes);
        Ok(bytes.len() as u16)
    }

    /// `tpm2_pcr_extend` (`disable_pcr_integrity`): extend PCR `pcr` in
    /// every allocated bank; `digests` must be one per bank in allocation
    /// order with matching algorithms (`tpm_pcr_extend`'s check).
    pub async fn pcr_extend<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        pcr: u32,
        digests: &[Digest],
    ) -> Result<()> {
        if pcr >= PLATFORM_PCR {
            return Err(Invalid::Pcr(pcr).into());
        }
        let banks = self.banks.as_slice();
        if digests.len() != banks.len() {
            return Err(Invalid::Bank(digests.first().map_or(Alg::NULL, |d| d.alg)).into());
        }
        for (d, b) in digests.iter().zip(banks) {
            if d.alg != b.alg {
                return Err(Invalid::Bank(d.alg).into());
            }
        }
        let sizes = self.banks.sizes();
        cmd::pcr_extend(buf, pcr, digests, &sizes[..digests.len()])?;
        self.transmit_cmd(hal, buf, 0).await.map(|_| ())
    }

    /// `tpm2_get_random`: fill `dest` (1..=`TPM_MAX_RNG_DATA` bytes) from
    /// the TPM's RNG, asking again up to `Retries::random` times when it
    /// returns fewer bytes than requested. Returns the bytes obtained.
    pub async fn get_random<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        dest: &mut [u8],
    ) -> Result<usize> {
        let max = dest.len();
        if max == 0 || max > MAX_RNG_DATA {
            return Err(Invalid::RandomLength(max).into());
        }
        let mut total = 0usize;
        let mut retries = self.cfg.retries.random;
        loop {
            let want = max - total;
            cmd::get_random(buf, want as u16)?;
            let len = self.transmit_cmd(hal, buf, 2).await?;
            let got = resp::get_random(&buf[..len], want)?;
            dest[total..total + got.len()].copy_from_slice(got);
            total += got.len();
            if total >= max || retries == 0 {
                break;
            }
            retries -= 1;
        }
        if total == 0 {
            return Err(BadResponse::Truncated {
                got: 0,
                want: max as u32,
            }
            .into());
        }
        Ok(total)
    }

    /// `tpm_transmit_cmd`: transmit the command in `buf` and return the
    /// response length, or the TPM's response code as `Error::Rc`;
    /// `Err(BadResponse::Truncated)` if the body is shorter than
    /// `min_body` (`-EFAULT`).
    pub async fn transmit_cmd<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        min_body: usize,
    ) -> Result<usize> {
        let len = self.transmit(hal, buf).await?;
        let h = Header::parse(&buf[..len]).ok_or(BadResponse::ShortHeader)?;
        let rc = Rc(h.code);
        if !rc.is_success() {
            if rc != Rc::TPM1_DISABLED && rc != Rc::TPM1_DEACTIVATED && rc != Rc::TESTING {
                log!(hal, Error, "A TPM error ({rc}) occurred");
            }
            return Err(Error::Device(Fault::Rc(rc)));
        }
        if len < min_body + HEADER_SIZE {
            return Err(BadResponse::Truncated {
                got: len,
                want: (min_body + HEADER_SIZE) as u32,
            }
            .into());
        }
        Ok(len)
    }

    /// `tpm_transmit`: run the command in `buf` (its header carries the
    /// length), retransmitting on `TPM2_RC_RETRY` / `TPM2_RC_TESTING` with
    /// a doubling back-off from `retry_delay` until it passes
    /// `retry_delay_max`. The response replaces the command in `buf`;
    /// returns its length. A response that still says `RETRY` after the
    /// back-off is returned as is (Linux logs "in retry loop" and lets
    /// `tpm_transmit_cmd` report the code).
    pub async fn transmit<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
    ) -> Result<usize> {
        self.check_started()?;
        let save_size = SAVE_SIZE.min(buf.len());
        let mut save = [0u8; SAVE_SIZE];
        save[..save_size].copy_from_slice(&buf[..save_size]);
        let command = Header::parse(buf).ok_or(BadResponse::ShortHeader)?.code;
        let mut delay = self.cfg.timeouts.retry_delay;
        loop {
            let len = self.try_transmit(hal, buf).await?;
            let rc = Rc(Header::parse(&buf[..len])
                .ok_or(BadResponse::ShortHeader)?
                .code);
            if !rc.is_retryable(command) {
                return Ok(len);
            }
            if delay > self.cfg.timeouts.retry_delay_max {
                if rc == Rc::RETRY {
                    log!(hal, Error, "in retry loop");
                } else {
                    log!(hal, Error, "self test is still running");
                }
                return Ok(len);
            }
            hal.sleep(delay).await;
            delay = delay.saturating_mul(2);
            buf[..save_size].copy_from_slice(&save[..save_size]);
        }
    }

    /// `tpm_try_transmit`: one attempt.
    async fn try_transmit<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
    ) -> Result<usize> {
        if buf.len() < HEADER_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: HEADER_SIZE,
                have: buf.len(),
            }
            .into());
        }
        let bufsiz = buf.len().min(BUFSIZE);
        let header = Header::parse(buf).ok_or(BadResponse::ShortHeader)?;
        let count = header.length;
        if count == 0 || count as usize > bufsiz {
            log!(hal, Error, "invalid count value {count:#x} {bufsiz:#x}");
            return Err(Invalid::CommandLength(count).into());
        }
        let cfg = self.cfg;
        self.xport.cmd_ready(hal, &cfg).await?;
        let r = self
            .send_and_receive(hal, buf, bufsiz, count, header.code)
            .await;
        // "Ensure go_idle() is called on every exit path from here on";
        // linux: its own failure is not reported (DEFINE_FREE discards it).
        hw::ignore(hal, Wait::CrbGoIdle, self.xport.go_idle(hal, &cfg).await);
        r
    }

    async fn send_and_receive<H: Sleep + Barrier + Diag>(
        &mut self,
        hal: &H,
        buf: &mut [u8],
        bufsiz: usize,
        count: u32,
        command: u32,
    ) -> Result<usize> {
        let cfg = self.cfg;
        let t = cfg.timeouts;
        self.xport.send(hal, &cfg, &buf[..count as usize]).await?;
        // Poll for completion for the ordinal's duration (no IRQ path).
        // Linux spins to the duration on a departed chip (TIS filters an
        // all-ones status to 0; CRB's `CTRL_START` reads "running" and its
        // `CTRL_CANCEL` "canceled"): a status that is not complete is
        // checked against the bus first.
        let xport = &self.xport;
        let probe = || {
            let status = xport.status();
            if xport.completed(status) {
                return Some(Ok(()));
            }
            if xport.is_gone() {
                return Some(Err(Error::Gone));
            }
            if xport.req_canceled(status) {
                return Some(Err(Fault::Canceled.into()));
            }
            None
        };
        let bound = Bound::new(t.response(command), t.transmit_poll);
        match wait::until(hal, Wait::Response { command }, bound, probe).await {
            Ok(Ok(())) => {}
            Ok(Err(e)) => {
                log!(hal, Error, "Operation Canceled");
                return Err(e);
            }
            Err(timeout) => {
                // "Operation Timed out": the wait event reports it.
                self.xport.cancel();
                return Err(timeout.into());
            }
        }
        let len = self.xport.recv(hal, &cfg, &mut buf[..bufsiz]).await?;
        let h = Header::parse(&buf[..len.min(bufsiz)]).ok_or(BadResponse::ShortHeader)?;
        if len < HEADER_SIZE || len != h.length as usize {
            return Err(BadResponse::Truncated {
                got: len,
                want: h.length,
            }
            .into());
        }
        Ok(len)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::header::cc;

    #[test]
    fn linux_timeouts() {
        let t = Timeouts::LINUX;
        assert_eq!(t.timeout_a, Duration::from_millis(750));
        assert_eq!(t.timeout_b, Duration::from_millis(4000));
        assert_eq!(t.timeout_c, Duration::from_millis(750));
        let t2 = t.with_tpm2();
        assert_eq!(t2.timeout_c, Duration::from_millis(200));
        assert_eq!(t2.timeout_d, Duration::from_millis(30));
        assert_eq!(t2.timeout_b, t.timeout_b);
        assert_eq!(t.response(cc::SELF_TEST), Duration::from_secs(3));
        let capped = Timeouts {
            response_cap: Duration::from_millis(10),
            ..t
        };
        assert_eq!(capped.response(cc::SELF_TEST), Duration::from_millis(10));
        assert_eq!(Config::LINUX.retries.transfer, 50);
        assert_eq!(Config::LINUX.retries.random, 5);
        assert_eq!(
            t.crb,
            Bound::new(Duration::from_millis(200), Duration::from_micros(50))
        );
    }
}

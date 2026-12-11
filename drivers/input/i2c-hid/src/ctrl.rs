//! The device: `struct i2c_hid` as a value, with the sequences of
//! `i2c-hid-core.c` as `async fn`s over any [`I2c`] adapter.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`I2cHid::new`] | `i2c_hid_core_probe` up to the first bus access |
//! | [`I2cHid::detect`] | `i2c_hid_probe_address` |
//! | [`I2cHid::fetch_descriptor`], [`use_descriptor`](I2cHid::use_descriptor) | `i2c_hid_fetch_hid_descriptor` (+ the DMI override), `i2c_hid_lookup_quirk` |
//! | [`I2cHid::identify`] | `__i2c_hid_core_probe` |
//! | [`I2cHid::set_power`] | `i2c_hid_set_power` / `i2c_hid_set_power_command` |
//! | [`I2cHid::start_reset`], [`finish_reset`](I2cHid::finish_reset), [`reset`](I2cHid::reset) | `i2c_hid_start_hwreset`, `i2c_hid_finish_hwreset` |
//! | [`I2cHid::parse`] | `i2c_hid_parse` (reset with retries, then the report descriptor) |
//! | [`I2cHid::start`] | `i2c_hid_core_register_hid`'s `I2C_HID_QUIRK_RE_POWER_ON` |
//! | [`I2cHid::on_input`] (sync), [`read_input`](I2cHid::read_input), [`poll_input`](I2cHid::poll_input) | `i2c_hid_get_input` / `i2c_hid_irq` |
//! | [`I2cHid::get_report`] | `i2c_hid_get_report` via `i2c_hid_get_raw_report` |
//! | [`I2cHid::set_report`], [`output_report`](I2cHid::output_report) | `i2c_hid_set_or_send_report` via `i2c_hid_output_raw_report` |
//! | [`I2cHid::suspend`], [`resume`](I2cHid::resume), [`shutdown`](I2cHid::shutdown) | `i2c_hid_core_suspend`, `i2c_hid_core_resume`, `i2c_hid_core_shutdown` |

use core::time::Duration;

use hid::{HID_MIN_BUFFER_SIZE, ReportType};
use hw::lifecycle;
use hw::time::{ms, us};
use hw::{Bound, Diag, Sleep, log};
use i2c::{BusError, Client, I2c};

use crate::error::{self, Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::quirks::{self, HidId, Quirks};
use crate::wire::cmd::{self, Command, PowerState};
use crate::wire::input::{self, Frame, LENGTH_SIZE};
use crate::wire::{DescError, HidDesc};

/// Every bounded wait and fixed delay, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// How long `i2c_hid_finish_hwreset` waits for the reset
    /// acknowledgement before warning and carrying on (1000 ms), and how
    /// often it looks at the interrupt line meanwhile (Linux sleeps on a
    /// wait queue its interrupt thread wakes; the 1 ms poll stands in for
    /// it).
    pub reset_ack: Bound,
    /// `I2C_HID_QUIRK_NO_IRQ_AFTER_RESET`: the fixed wait instead of the
    /// acknowledgement (`msleep(100)`).
    pub no_irq_after_reset: Duration,
    /// After a successful `SET_POWER ON` (`msleep(60)`: "Goodix Windows
    /// even waits 60 ms after (other?) PWR_ON requests").
    pub power_on_settle: Duration,
    /// Before the second try of a failed `SET_POWER ON` or address probe
    /// (`usleep_range(400, 500)`: STM and Weida parts asleep need 400 µs
    /// after a clock edge).
    pub wake_retry: Duration,
    /// After a failed `i2c_hid_start_hwreset` in `i2c_hid_parse`, before
    /// trying again (`msleep(1000)`).
    pub reset_retry: Duration,
    /// `I2C_HID_QUIRK_DELAY_WAKEUP_AFTER_RESUME` (`msleep(1500)`).
    pub resume_wakeup_delay: Duration,
    /// How often [`I2cHid::poll_input`] looks at the interrupt line (ours,
    /// 1 ms).
    pub input_poll: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        reset_ack: Bound::new(ms(1000), ms(1)),
        no_irq_after_reset: ms(100),
        power_on_settle: ms(60),
        wake_retry: us(400),
        reset_retry: ms(1000),
        resume_wakeup_delay: ms(1500),
        input_poll: ms(1),
    };
}

/// How often Linux tries again, as data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// Resets [`I2cHid::parse`] retries after the first fails
    /// (`i2c_hid_parse`'s `tries = 3`).
    pub reset: u8,
    /// Retries of an address detect or a `SET_POWER ON` that failed, each
    /// after `Timeouts::wake_retry` (Linux tries once more: "STM and Weida
    /// parts" asleep NAK the first clock edge).
    pub wake: u8,
}

impl Retries {
    /// Linux's counts.
    pub const LINUX: Self = Self { reset: 3, wake: 1 };
}

/// The power sequencing a devicetree glue driver does around the core
/// (`i2c-hid-of.c`, `i2c-hid-of-elan.c`, `i2c-hid-of-goodix.c`). The
/// regulators and the reset GPIO are the caller's; these are the delays it
/// applies in its `power_up` before handing the device to [`I2cHid`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The devicetree `compatible`.
    pub compatible: &'static str,
    /// `hid_descriptor_address`.
    pub hid_desc_register: u16,
    /// After the supplies come up, before releasing reset (`post_power_delay_ms`).
    pub post_power_delay: Duration,
    /// After releasing reset (`post_gpio_reset_on_delay_ms` /
    /// `post_gpio_reset_delay_ms` / `post-reset-deassert-delay-ms`).
    pub post_reset_delay: Duration,
    /// After asserting reset on power-down (`post_gpio_reset_off_delay_ms`).
    pub post_reset_off_delay: Duration,
}

const fn board(
    compatible: &'static str,
    post_power_ms: u64,
    post_reset_ms: u64,
    off_ms: u64,
) -> Board {
    Board {
        compatible,
        hid_desc_register: 0x0001,
        post_power_delay: Duration::from_millis(post_power_ms),
        post_reset_delay: Duration::from_millis(post_reset_ms),
        post_reset_off_delay: Duration::from_millis(off_ms),
    }
}

/// `elan_i2c_hid_of_match[]` and `goodix_i2c_hid_of_match[]`: the boards
/// whose descriptor address and delays Linux hard-codes. (Generic
/// `hid-over-i2c` nodes carry them as `hid-descr-addr`,
/// `post-power-on-delay-ms` and `post-reset-deassert-delay-ms`; ACPI
/// `PNP0C50` devices return the address from `_DSM`.)
pub const BOARDS: &[Board] = &[
    board("elan,ekth6915", 1, 300, 0),
    board("elan,ekth6a12nay", 10, 300, 0),
    board("focaltech,ft8112", 10, 150, 0),
    board("ilitek,ili9882t", 1, 200, 65),
    board("ilitek,ili2901", 10, 100, 0),
    board("parade,tc3408", 10, 300, 0),
    board("goodix,gt7375p", 10, 180, 0),
];

/// The row of [`BOARDS`] for a devicetree `compatible`.
#[must_use]
pub fn board_for(compatible: &str) -> Option<&'static Board> {
    BOARDS.iter().find(|b| b.compatible == compatible)
}

/// What the platform tells the core (`i2c_hid_core_probe`'s arguments)
/// and the bounds it waits under.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// The register holding the HID descriptor (ACPI `_DSM` function 1,
    /// devicetree `hid-descr-addr`).
    pub hid_desc_register: u16,
    /// Quirks to use instead of the [`quirks::lookup`] row for the
    /// descriptor's vendor/product (`None`: Linux's table).
    pub quirks: Option<Quirks>,
    /// The retry counts ([`Retries::LINUX`]).
    pub retries: Retries,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults with the descriptor at `hid_desc_register`.
    #[must_use]
    pub const fn new(hid_desc_register: u16) -> Self {
        Self {
            hid_desc_register,
            quirks: None,
            retries: Retries::LINUX,
            timeouts: Timeouts::LINUX,
        }
    }

    /// The configuration for one of Linux's hard-coded [`BOARDS`].
    #[must_use]
    pub const fn for_board(b: &Board) -> Self {
        Self::new(b.hid_desc_register)
    }

    /// With other bounds.
    #[must_use]
    pub const fn with_timeouts(self, timeouts: Timeouts) -> Self {
        Self { timeouts, ..self }
    }

    /// With a fixed quirk set.
    #[must_use]
    pub const fn with_quirks(self, quirks: Quirks) -> Self {
        Self {
            quirks: Some(quirks),
            ..self
        }
    }
}

/// How a reset ended (`i2c_hid_finish_hwreset`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ResetAck {
    /// The device sent its zero-length input report.
    Acked,
    /// `I2C_HID_QUIRK_NO_IRQ_AFTER_RESET`: the fixed delay passed.
    Assumed,
    /// Nothing within `Timeouts::reset_ack`. Linux warns ("device did not
    /// ack reset within 1000 ms") and carries on; so does the driver.
    TimedOut,
}

/// What one input-register read gave (`i2c_hid_get_input`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Input {
    /// A report: `len` bytes at `buf[LENGTH_SIZE..LENGTH_SIZE + len]`
    /// ([`Input::report`]). `clamped`: the length was out of range and
    /// `BAD_INPUT_SIZE` replaced it by the read size.
    Report {
        /// Bytes of report data (report id first, if the device numbers
        /// its reports).
        len: usize,
        /// The device's length was replaced.
        clamped: bool,
    },
    /// The zero-length report that acknowledges a pending reset.
    ResetAck,
    /// A zero-length report with no reset pending: nothing to report, or a
    /// device-initiated reset. Linux ignores it.
    Empty,
    /// `0xffff` from a `BOGUS_IRQ` device; ignored.
    Bogus,
    /// A length below 2 or beyond the read ("incomplete report"); dropped.
    Incomplete {
        /// What the device claimed.
        claimed: u16,
    },
}

impl Input {
    /// The report data in `buf` (what was read), if this is a report.
    #[inline]
    #[must_use]
    pub fn report<'a>(&self, buf: &'a [u8]) -> Option<&'a [u8]> {
        match *self {
            Self::Report { len, .. } => buf.get(LENGTH_SIZE..LENGTH_SIZE + len),
            _ => None,
        }
    }
}

/// A probe for the device's interrupt line (`ATTN`), which is the
/// caller's: a GPIO read, a flag the caller's interrupt handler set, or
/// [`polled`]. It is handed the bus so a caller (or a simulation) whose
/// line state lives beside the adapter can reach it.
pub trait Attn<B: ?Sized> {
    /// Is the line asserted?
    fn asserted(&mut self, bus: &mut B) -> bool;
    /// Is there a line at all? Without one, a reset acknowledgement (a
    /// zero length) cannot be told from an idle device (also a zero
    /// length), so [`I2cHid::finish_reset`] waits the fixed
    /// `Timeouts::no_irq_after_reset` instead and then drains the input
    /// register once. Default: yes.
    fn has_line(&self) -> bool {
        true
    }
}

impl<B: ?Sized, F: FnMut(&mut B) -> bool> Attn<B> for F {
    #[inline]
    fn asserted(&mut self, bus: &mut B) -> bool {
        self(bus)
    }
}

/// No line: treat it as always asserted and read the input register on
/// every poll. This relies on the device answering a zero length when it
/// has nothing to report (what conforming devices and the model do); a
/// device that answers garbage needs a real line. Resets without a line
/// take the `NO_IRQ_AFTER_RESET` path ([`Attn::has_line`]).
#[derive(Debug, Clone, Copy, Default)]
pub struct Polled;

impl<B: ?Sized> Attn<B> for Polled {
    #[inline]
    fn asserted(&mut self, _: &mut B) -> bool {
        true
    }
    fn has_line(&self) -> bool {
        false
    }
}

/// [`Polled`] as a value.
pub const fn polled() -> Polled {
    Polled
}

/// Where the device stands: what the driver last did to it and saw back.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum State {
    /// [`I2cHid::new`]: nothing on the bus yet.
    Attached,
    /// The HID descriptor is known ([`I2cHid::identify`],
    /// [`use_descriptor`](I2cHid::use_descriptor)); no power command yet.
    Identified,
    /// `RESET` sent; its acknowledgement (`I2C_HID_RESET_PENDING`) not yet
    /// seen. Powered on.
    Resetting,
    /// The last power command was `SET_POWER ON`, no reset pending.
    On,
    /// The last power command was `SET_POWER SLEEP`.
    Asleep,
}

hw::staged! {
    State {
        Attached => Attached,
        Identified => Configured,
        Resetting => Reset,
        On => Running,
        Asleep => Stopped,
    }
}

/// What identification found: the descriptor, and the quirks resolved
/// from it once (the configured set, or Linux's table row for its
/// vendor/product).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Identity {
    desc: HidDesc,
    quirks: Quirks,
}

/// One I2C-HID device: its address, configuration, what identification
/// found, and its [`State`]. Holds no reference to the bus; every
/// operation is handed the adapter by `&mut`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct I2cHid {
    client: Client,
    cfg: Config,
    ident: Option<Identity>,
    state: State,
}

impl I2cHid {
    /// Attach to the device at `client.addr`: validate, touch nothing.
    pub fn new(client: Client, cfg: Config) -> core::result::Result<Self, Invalid> {
        if !client.addr.is_valid() {
            return Err(Invalid::Address);
        }
        Ok(Self {
            client,
            cfg,
            ident: None,
            state: State::Attached,
        })
    }

    /// The client (address).
    #[must_use]
    pub const fn client(&self) -> Client {
        self.client
    }
    /// The configuration.
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The bounds in use.
    #[must_use]
    pub const fn timeouts(&self) -> &Timeouts {
        &self.cfg.timeouts
    }
    /// Where the device stands.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    /// The quirks in effect: resolved once the descriptor is known (the
    /// configured set, or the table's row); before that the configured
    /// set, if any.
    #[must_use]
    pub const fn quirks(&self) -> Quirks {
        match (&self.ident, self.cfg.quirks) {
            (Some(i), _) => i.quirks,
            (None, Some(q)) => q,
            (None, None) => Quirks::NONE,
        }
    }
    /// The HID descriptor, once fetched.
    #[must_use]
    pub const fn desc(&self) -> Option<&HidDesc> {
        match &self.ident {
            Some(i) => Some(&i.desc),
            None => None,
        }
    }
    /// The vendor/product id, once the descriptor is known.
    #[must_use]
    pub fn id(&self) -> Option<HidId> {
        self.ident
            .map(|i| HidId::new(i.desc.vendor_id, i.desc.product_id))
    }
    /// Is a reset waiting for its acknowledgement (`I2C_HID_RESET_PENDING`)?
    #[must_use]
    pub const fn reset_pending(&self) -> bool {
        matches!(self.state, State::Resetting)
    }
    /// The power state last commanded successfully.
    #[must_use]
    pub const fn power(&self) -> Option<PowerState> {
        match self.state {
            State::Resetting | State::On => Some(PowerState::On),
            State::Asleep => Some(PowerState::Sleep),
            State::Attached | State::Identified => None,
        }
    }

    /// For the proofs: a reset in flight without the bus.
    #[cfg(kani)]
    pub(crate) fn force_reset_pending_for_proofs(&mut self) {
        self.state = State::Resetting;
    }

    fn need_desc<E: BusError>(&self) -> Result<HidDesc, E> {
        self.desc()
            .copied()
            .ok_or(Error::Invalid(Invalid::NoDescriptor))
    }

    /// Use `desc` as the HID descriptor (a DMI override, or one fetched
    /// out of band): validate it and resolve its quirks, once.
    pub fn use_descriptor(&mut self, desc: HidDesc) -> core::result::Result<(), DescError> {
        desc.validate()?;
        let quirks = self
            .cfg
            .quirks
            .unwrap_or_else(|| quirks::lookup(HidId::new(desc.vendor_id, desc.product_id)));
        self.ident = Some(Identity { desc, quirks });
        if self.state == State::Attached {
            self.state = State::Identified;
        }
        Ok(())
    }

    /// A pending reset is over (acknowledged, assumed or given up on):
    /// the device is powered on with no reset pending.
    fn reset_settled<H: Diag + ?Sized>(&mut self, hal: &H) {
        if self.reset_pending() {
            lifecycle::enter(hal, &mut self.state, State::On);
        }
    }
    // --- transfers -------------------------------------------------------

    /// `i2c_hid_xfer`: write then read in one transaction, either half
    /// omitted when empty.
    async fn xfer<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        wr: &[u8],
        rd: &mut [u8],
    ) -> Result<(), B::Error> {
        let r = match (wr.is_empty(), rd.is_empty()) {
            (false, false) => self.client.write_read(bus, hal, wr, rd).await,
            (false, true) => self.client.send(bus, hal, wr).await,
            (true, false) => self.client.recv(bus, hal, rd).await,
            (true, true) => Ok(()),
        };
        r.map_err(error::from_bus)
    }

    /// `i2c_hid_probe_address`: a one-byte read (`i2c_smbus_read_byte`),
    /// tried again after `Timeouts::wake_retry` for parts that wake on the
    /// first clock edge. `ControllerGone` means nothing answers.
    pub async fn detect<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        let mut b = [0u8; 1];
        let mut left = self.cfg.retries.wake;
        loop {
            let r = self.xfer(bus, hal, &[], &mut b).await;
            if r.is_ok() || left == 0 {
                return r;
            }
            left -= 1;
            hal.sleep(self.cfg.timeouts.wake_retry).await;
        }
    }

    /// `i2c_hid_fetch_hid_descriptor`: read 30 bytes from the descriptor
    /// register, check `bcdVersion` and `wHIDDescLength`, then look up the
    /// quirks for its vendor/product. A read failure is reported as the
    /// bus error (Linux folds it into `-ENODEV`).
    pub async fn fetch_descriptor<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<HidDesc, B::Error> {
        let mut b = [0u8; HidDesc::SIZE];
        let reg = self.cfg.hid_desc_register.to_le_bytes();
        if let Err(e) = self.xfer(bus, hal, &reg, &mut b).await {
            log!(hal, Error, "failed to fetch HID descriptor");
            return Err(e);
        }
        let desc = HidDesc::from_bytes(&b);
        if let Err(e) = self.use_descriptor(desc) {
            log!(hal, Error, "{e}");
            return Err(e.into());
        }
        log!(
            hal,
            Info,
            "{} {:04X}:{:04X} quirks {:?}",
            self.client.addr,
            desc.vendor_id,
            desc.product_id,
            self.quirks()
        );
        Ok(desc)
    }

    /// `__i2c_hid_core_probe`: [`detect`](Self::detect), then
    /// [`fetch_descriptor`](Self::fetch_descriptor).
    pub async fn identify<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<HidDesc, B::Error> {
        self.detect(bus, hal).await?;
        self.fetch_descriptor(bus, hal).await
    }

    // --- commands --------------------------------------------------------

    async fn command<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        c: &Command,
    ) -> Result<(), B::Error> {
        let d = self.need_desc()?;
        let req = cmd::command_request(d.command_register, c);
        self.xfer(bus, hal, req.as_bytes(), &mut []).await
    }

    /// `i2c_hid_set_power`: `SET_POWER` to `state`; a failed `ON` is tried
    /// once more after `Timeouts::wake_retry`, and a successful `ON` is
    /// followed by `Timeouts::power_on_settle`.
    pub async fn set_power<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        state: PowerState,
    ) -> Result<(), B::Error> {
        let c = Command::set_power(state);
        let mut r = self.command(bus, hal, &c).await;
        let mut left = if state == PowerState::On {
            self.cfg.retries.wake
        } else {
            0
        };
        while r.is_err() && left > 0 {
            left -= 1;
            hal.sleep(self.cfg.timeouts.wake_retry).await;
            r = self.command(bus, hal, &c).await;
        }
        if r.is_err() {
            log!(hal, Error, "failed to change power setting.");
            return r;
        }
        let to = match state {
            PowerState::On => State::On,
            PowerState::Sleep => State::Asleep,
        };
        lifecycle::enter(hal, &mut self.state, to);
        if state == PowerState::On {
            hal.sleep(self.cfg.timeouts.power_on_settle).await;
        }
        Ok(())
    }

    /// `i2c_hid_start_hwreset`: power on, mark the reset pending, send
    /// `RESET`. If `RESET` fails the pending mark is cleared and the device
    /// is put back to sleep (that `SET_POWER`'s own failure is ignored).
    pub async fn start_reset<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        self.set_power(bus, hal, PowerState::On).await?;
        lifecycle::enter(hal, &mut self.state, State::Resetting);
        if let Err(e) = self.command(bus, hal, &Command::RESET).await {
            log!(hal, Error, "failed to reset device");
            lifecycle::enter(hal, &mut self.state, State::On);
            // linux: i2c_hid_start_hwreset() ignores this SET_POWER's result
            let r = self.set_power(bus, hal, PowerState::Sleep).await;
            hw::ignore(hal, Wait::PowerSleep, r);
            return Err(e);
        }
        Ok(())
    }

    /// `i2c_hid_finish_hwreset`: wait for the acknowledgement (the
    /// zero-length input report, read when `attn` is asserted) for up to
    /// `Timeouts::reset_ack`, or the fixed `no_irq_after_reset` with that
    /// quirk (or with no line, [`Attn::has_line`]); then `SET_POWER ON`
    /// unless `NO_WAKEUP_AFTER_RESET`.
    ///
    /// Reads during the wait go to a [`HID_MIN_BUFFER_SIZE`]-byte buffer on
    /// the stack, as Linux's do before `i2c_hid_start` sizes its buffers; a
    /// report that arrives meanwhile is discarded. Read errors are ignored,
    /// as the interrupt thread ignores them; a device that has gone shows
    /// up as [`ResetAck::TimedOut`] and then the failed `SET_POWER`.
    pub async fn finish_reset<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        mut attn: impl Attn<B>,
    ) -> Result<ResetAck, B::Error> {
        self.finish_reset_with(bus, hal, &mut attn).await
    }

    async fn finish_reset_with<B: I2c + ?Sized, H: Sleep + Diag + ?Sized, A: Attn<B>>(
        &mut self,
        bus: &mut B,
        hal: &H,
        attn: &mut A,
    ) -> Result<ResetAck, B::Error> {
        let t = self.cfg.timeouts;
        let ack = if self.quirks().contains(Quirks::NO_IRQ_AFTER_RESET) {
            hal.sleep(t.no_irq_after_reset).await;
            self.reset_settled(hal);
            ResetAck::Assumed
        } else if !attn.has_line() {
            // No line to tell the acknowledgement from an idle device:
            // the quirk's fixed wait, then drain the acknowledgement so it
            // does not surface later.
            hal.sleep(t.no_irq_after_reset).await;
            let mut b = [0u8; HID_MIN_BUFFER_SIZE as usize];
            let r = self.read_input(bus, hal, &mut b).await;
            hw::ignore(hal, Wait::ResetAck, r);
            self.reset_settled(hal);
            ResetAck::Assumed
        } else {
            let deadline = t.reset_ack.deadline(hal.now());
            loop {
                if attn.asserted(bus) {
                    let mut b = [0u8; HID_MIN_BUFFER_SIZE as usize];
                    let r = self.read_input(bus, hal, &mut b).await;
                    hw::ignore(hal, Wait::ResetAck, r);
                }
                if !self.reset_pending() {
                    break ResetAck::Acked;
                }
                if hal.now() >= deadline {
                    log!(
                        hal,
                        Warn,
                        "device did not ack reset within {:?}",
                        t.reset_ack.limit
                    );
                    self.reset_settled(hal);
                    break ResetAck::TimedOut;
                }
                hal.sleep(t.reset_ack.poll).await;
            }
        };
        if !self.quirks().contains(Quirks::NO_WAKEUP_AFTER_RESET) {
            self.set_power(bus, hal, PowerState::On).await?;
        }
        Ok(ack)
    }

    /// [`start_reset`](Self::start_reset) then
    /// [`finish_reset`](Self::finish_reset).
    pub async fn reset<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        attn: impl Attn<B>,
    ) -> Result<ResetAck, B::Error> {
        self.start_reset(bus, hal).await?;
        self.finish_reset(bus, hal, attn).await
    }

    /// `i2c_hid_parse`: check `wReportDescLength`, reset (retried
    /// `Config::retries.reset` times; a failed `RESET` waits
    /// `Timeouts::reset_retry` first), then read the report descriptor into
    /// `out`. Returns its length.
    pub async fn parse<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        mut attn: impl Attn<B>,
        out: &mut [u8],
    ) -> Result<usize, B::Error> {
        let d = self.need_desc()?;
        let n = usize::from(d.report_desc_len()?);
        if out.len() < n {
            return Err(Invalid::BufferTooSmall {
                need: n,
                have: out.len(),
            }
            .into());
        }
        let mut tries = self.cfg.retries.reset;
        loop {
            let r = match self.start_reset(bus, hal).await {
                Ok(()) => self
                    .finish_reset_with(bus, hal, &mut attn)
                    .await
                    .map(|_| ()),
                Err(e) => {
                    hal.sleep(self.cfg.timeouts.reset_retry).await;
                    Err(e)
                }
            };
            match r {
                Ok(()) => break,
                Err(_) if tries > 0 => tries -= 1,
                Err(e) => return Err(e),
            }
        }
        let reg = d.report_desc_register.to_le_bytes();
        if let Err(e) = self.xfer(bus, hal, &reg, &mut out[..n]).await {
            log!(hal, Error, "reading report descriptor failed");
            return Err(e);
        }
        Ok(n)
    }

    /// The `I2C_HID_QUIRK_RE_POWER_ON` tail of `i2c_hid_core_register_hid`
    /// ("at least some QTEC devices need this after initialization").
    /// Nothing for other devices.
    pub async fn start<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        if self.quirks().contains(Quirks::RE_POWER_ON) {
            self.set_power(bus, hal, PowerState::On).await?;
        }
        Ok(())
    }

    // --- input -----------------------------------------------------------

    /// How many bytes to read from the input register into a buffer of
    /// `buf_len`: `wMaxInputLength` capped at the buffer, at least the
    /// 2-byte length.
    pub fn input_read_len<E: BusError>(&self, buf_len: usize) -> Result<usize, E> {
        let d = self.need_desc()?;
        if buf_len < LENGTH_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: LENGTH_SIZE,
                have: buf_len,
            }
            .into());
        }
        Ok(usize::from(input::read_size(d.max_input_length, buf_len)).max(LENGTH_SIZE))
    }

    /// The interrupt path's entry, synchronous and never waiting: classify
    /// the bytes read from the input register (`frame`, as many as
    /// [`input_read_len`](Self::input_read_len) said) and settle a pending
    /// reset if this is its acknowledgement. For a caller whose interrupt
    /// handler issues the read itself.
    #[inline]
    pub fn on_input(&mut self, frame: &[u8]) -> Input {
        if frame.len() < LENGTH_SIZE {
            return Input::Incomplete { claimed: 0 };
        }
        let ret = input::length(frame);
        let read = frame.len().min(usize::from(u16::MAX)) as u16;
        match input::classify(
            ret,
            read,
            self.quirks().contains(Quirks::BOGUS_IRQ),
            self.quirks().contains(Quirks::BAD_INPUT_SIZE),
        ) {
            Frame::Empty if self.reset_pending() => {
                // The input path is sync and has no `hal`: no lifecycle event.
                self.state = State::On;
                Input::ResetAck
            }
            Frame::Empty => Input::Empty,
            Frame::Bogus => Input::Bogus,
            Frame::Report { len, clamped } => Input::Report {
                len: usize::from(len),
                clamped,
            },
            Frame::Incomplete { claimed } => Input::Incomplete { claimed },
        }
    }

    /// `i2c_hid_get_input`: read the input register into `buf` and
    /// classify it ([`on_input`](Self::on_input)). The report, if any, is
    /// at [`Input::report`]`(buf)`.
    pub async fn read_input<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        buf: &mut [u8],
    ) -> Result<Input, B::Error> {
        let n = self.input_read_len(buf.len())?;
        self.xfer(bus, hal, &[], &mut buf[..n]).await?;
        let r = self.on_input(&buf[..n]);
        match r {
            Input::Incomplete { claimed } => {
                log!(hal, Error, "incomplete report ({n}/{claimed})");
            }
            Input::Bogus => log!(hal, Debug, "IRQ triggered but there's no data"),
            _ => {}
        }
        Ok(r)
    }

    /// Wait for `attn`, read, and return the first report; zero-length,
    /// bogus and incomplete reads are consumed on the way. Gives up with
    /// `Timeout { waiting_for: Wait::Input, .. }` after `within`, polling
    /// every `Timeouts::input_poll`. (Linux has no such bound: its
    /// interrupt thread runs whenever the line fires; `within` is the
    /// caller's.)
    pub async fn poll_input<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        mut attn: impl Attn<B>,
        buf: &mut [u8],
        within: Duration,
    ) -> Result<Input, B::Error> {
        let deadline = hal.now() + within;
        loop {
            if attn.asserted(bus) {
                let r = self.read_input(bus, hal, buf).await?;
                if matches!(r, Input::Report { .. }) {
                    return Ok(r);
                }
            }
            if hal.now() >= deadline {
                return Err(Error::Timeout {
                    waiting_for: Wait::Input,
                    timeout: hw::Timeout::new(within),
                });
            }
            hal.sleep(self.cfg.timeouts.input_poll).await;
        }
    }

    // --- reports ---------------------------------------------------------

    /// `i2c_hid_get_report`: `GET_REPORT` of `ty`/`report_id`, the device
    /// answering through the data register in the same transaction. `buf`
    /// receives the 2-byte length and the report; the report is moved to
    /// the front, so on return `buf[..n]` is the report (id first when
    /// numbered) and `n` is returned. `n` is 0 for an empty response. An
    /// output report cannot be read (`Invalid::ReportType`).
    pub async fn get_report<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        ty: ReportType,
        report_id: u8,
        buf: &mut [u8],
    ) -> Result<usize, B::Error> {
        if ty == ReportType::Output {
            return Err(Invalid::ReportType.into());
        }
        let d = self.need_desc()?;
        if buf.len() <= LENGTH_SIZE {
            return Err(Invalid::BufferTooSmall {
                need: LENGTH_SIZE + 1,
                have: buf.len(),
            }
            .into());
        }
        let req = cmd::get_report_request(d.command_register, d.data_register, ty, report_id);
        if let Err(e) = self.xfer(bus, hal, req.as_bytes(), buf).await {
            log!(hal, Error, "failed to get a report from device");
            return Err(e);
        }
        let ret = usize::from(input::length(&*buf));
        if ret <= LENGTH_SIZE {
            return Ok(0);
        }
        let n = (buf.len() - LENGTH_SIZE).min(ret - LENGTH_SIZE);
        buf.copy_within(LENGTH_SIZE..LENGTH_SIZE + n, 0);
        if report_id != 0 && n != 0 && buf[0] != report_id {
            log!(
                hal,
                Error,
                "device returned incorrect report ({} vs {} expected)",
                buf[0],
                report_id
            );
            return Err(Error::Device(Fault::ReportIdMismatch {
                want: report_id,
                got: buf[0],
            }));
        }
        Ok(n)
    }

    /// `i2c_hid_set_or_send_report(.., do_set = true)`: `SET_REPORT` of an
    /// output or feature report, `data` without the report id (the id goes
    /// in the command and, when non-zero, before the data). The request is
    /// built in `scratch` (at least
    /// [`cmd::set_report_request_len`]`(report_id, data.len())` bytes).
    pub async fn set_report<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        ty: ReportType,
        report_id: u8,
        data: &[u8],
        scratch: &mut [u8],
    ) -> Result<(), B::Error> {
        if ty == ReportType::Input {
            return Err(Invalid::ReportType.into());
        }
        let d = self.need_desc()?;
        check_report_len(report_id, data.len())?;
        let need = cmd::set_report_request_len(report_id, data.len());
        let n = cmd::set_report_request(
            scratch,
            d.command_register,
            d.data_register,
            ty,
            report_id,
            data,
        )
        .ok_or(Invalid::BufferTooSmall {
            need,
            have: scratch.len(),
        })?;
        self.send_report(bus, hal, &scratch[..n]).await
    }

    /// `i2c_hid_set_or_send_report(.., do_set = false)`
    /// (`i2c_hid_output_report`): an output report written to
    /// `wOutputRegister`. `Unsupported::OutputRegister` on a device whose
    /// `wMaxOutputLength` is 0. `scratch` needs
    /// [`cmd::output_report_request_len`]`(report_id, data.len())` bytes.
    pub async fn output_report<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        report_id: u8,
        data: &[u8],
        scratch: &mut [u8],
    ) -> Result<(), B::Error> {
        let d = self.need_desc()?;
        check_report_len(report_id, data.len())?;
        if d.max_output_length == 0 {
            return Err(Unsupported::OutputRegister.into());
        }
        let need = cmd::output_report_request_len(report_id, data.len());
        let n = cmd::output_report_request(scratch, d.output_register, report_id, data).ok_or(
            Invalid::BufferTooSmall {
                need,
                have: scratch.len(),
            },
        )?;
        self.send_report(bus, hal, &scratch[..n]).await
    }

    async fn send_report<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        bus: &mut B,
        hal: &H,
        bytes: &[u8],
    ) -> Result<(), B::Error> {
        if let Err(e) = self.xfer(bus, hal, bytes, &mut []).await {
            log!(hal, Error, "failed to set a report to device");
            return Err(e);
        }
        Ok(())
    }

    // --- power management ------------------------------------------------

    /// `i2c_hid_core_suspend`: `SET_POWER SLEEP` unless
    /// `NO_SLEEP_ON_SUSPEND`. (Linux ignores that command's failure; the
    /// result is returned here for the caller to ignore.) Masking the
    /// interrupt and powering the device down are the caller's.
    pub async fn suspend<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        if self.quirks().contains(Quirks::NO_SLEEP_ON_SUSPEND) {
            return Ok(());
        }
        self.set_power(bus, hal, PowerState::Sleep).await
    }

    /// `i2c_hid_core_resume` after the caller has powered the device and
    /// unmasked its interrupt: `DELAY_WAKEUP_AFTER_RESUME`'s wait, then a
    /// full reset with `RESET_ON_RESUME`, else `SET_POWER ON`.
    pub async fn resume<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
        attn: impl Attn<B>,
    ) -> Result<(), B::Error> {
        if self.quirks().contains(Quirks::DELAY_WAKEUP_AFTER_RESUME) {
            hal.sleep(self.cfg.timeouts.resume_wakeup_delay).await;
        }
        if self.quirks().contains(Quirks::RESET_ON_RESUME) {
            self.reset(bus, hal, attn).await.map(|_| ())
        } else {
            self.set_power(bus, hal, PowerState::On).await
        }
    }

    /// `i2c_hid_core_shutdown`: `SET_POWER SLEEP`.
    pub async fn shutdown<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        hal: &H,
    ) -> Result<(), B::Error> {
        self.set_power(bus, hal, PowerState::Sleep).await
    }
}

/// A report whose formatted length (2 + id + data) does not fit 16 bits.
fn check_report_len<E: BusError>(report_id: u8, data_len: usize) -> Result<(), E> {
    if cmd::report_len(report_id, data_len) > usize::from(u16::MAX) {
        return Err(Invalid::ReportTooLong(data_len).into());
    }
    Ok(())
}

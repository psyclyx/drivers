//! The controller: `drivers/input/serio/i8042.c` without the serio bus,
//! the IRQ plumbing and the platform glue.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | the static state of `i8042.c` (touches nothing) |
//! | [`Controller::poll`] | `i8042_handle_data` / `i8042_interrupt` (the byte, its port and flags; the serio delivery is the caller's) |
//! | [`Controller::flush`] | `i8042_flush` |
//! | [`Controller::command`] | `__i8042_command` / `i8042_command` |
//! | [`Controller::kbd_write`], [`aux_write`](Controller::aux_write) | `i8042_kbd_write`, `i8042_aux_write` |
//! | [`Controller::controller_check`] | `i8042_controller_check` |
//! | [`Controller::controller_selftest`] | `i8042_controller_selftest` |
//! | [`Controller::controller_init`] | `i8042_controller_init` |
//! | [`Controller::check_aux`] | `i8042_check_aux` (the IRQ delivery test polled) |
//! | [`Controller::check_mux`], [`set_mux_mode`](Controller::set_mux_mode) | `i8042_check_mux`, `i8042_set_mux_mode` |
//! | [`Controller::enable_kbd_port`], [`enable_aux_port`](Controller::enable_aux_port), [`enable_mux_ports`](Controller::enable_mux_ports) | the same names |
//! | [`Controller::controller_reset`] | `i8042_controller_reset` |
//! | [`Controller::probe`] | `i8042_init` + `i8042_probe` (`i8042_setup_aux`, `i8042_setup_kbd`) |
//!
//! Everything that waits is an `async fn` whose only `Pending` comes from
//! `Hal::sleep`, bounded by [`Timeouts`].

use core::time::Duration;

use pure_hw::wait::{wait_bit, wait_for};
use pure_hw::{Hal, Mmio, Reg, log};

use crate::error::{Error, Invalid, Result, Unsupported, Wait};
use crate::ps2::{Ps2Port, RxByte, RxFlags};
use crate::quirks::{Quirks, ResetMode};
use crate::regs::{
    CMD_OFF, Ctr, DATA_OFF, I8042_BUFFER_SIZE, I8042_CTL_TIMEOUT, I8042_NUM_MUX_PORTS,
    I8042_RET_CTL_TEST, Status,
};
use crate::wire::Cmd;

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values. A bound `x` is polled every `x_poll`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `IBF` to clear / `OBF` to set (`i8042_wait_write` / `i8042_wait_read`:
    /// `I8042_CTL_TIMEOUT` × `udelay(50)` = 500 ms).
    pub ctl: Duration,
    /// Poll interval for the above (`udelay(50)`).
    pub ctl_poll: Duration,
    /// Pause between flushed bytes (`i8042_flush`: `udelay(50)`).
    pub flush_delay: Duration,
    /// Pause between self-test attempts (`i8042_controller_selftest`: `msleep(50)`).
    pub selftest_retry: Duration,
    /// Pause between CTR re-reads (`i8042_controller_init`: `udelay(50)`).
    pub ctr_reread_delay: Duration,
    /// `CTR.AUXDIS` to follow an AUX enable/disable (`i8042_toggle_aux`:
    /// 100 × `udelay(50)` = 5 ms).
    pub aux_toggle: Duration,
    /// Poll interval for the above (`udelay(50)`).
    pub aux_toggle_poll: Duration,
    /// The loopback byte of the AUX IRQ test (`i8042_check_aux`: 250 ms).
    pub aux_irq_test: Duration,
    /// A device's ACK to a byte (`__ps2_command`: 200 ms).
    pub ps2_sendbyte: Duration,
    /// A device's ACK to `RESET_BAT` ("Synaptics perform the reset before
    /// ACKing": 1000 ms).
    pub ps2_sendbyte_reset: Duration,
    /// A device's response (`__ps2_command`: 500 ms).
    pub ps2_command: Duration,
    /// The response to `RESET_BAT` (4000 ms).
    pub ps2_reset: Duration,
    /// The second response byte of `RESET_BAT` once the first arrived
    /// (`ps2_adjust_timeout`: 100 ms).
    pub ps2_reset_tail: Duration,
    /// How often the port is polled for a device's byte while a PS/2
    /// command waits (Linux sleeps on a wait queue; 50 µs here).
    pub ps2_poll: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        ctl: Duration::from_micros(50 * I8042_CTL_TIMEOUT as u64),
        ctl_poll: Duration::from_micros(50),
        flush_delay: Duration::from_micros(50),
        selftest_retry: Duration::from_millis(50),
        ctr_reread_delay: Duration::from_micros(50),
        // 100 polls x udelay(50) in i8042_toggle_aux().
        aux_toggle: Duration::from_millis(5),
        aux_toggle_poll: Duration::from_micros(50),
        aux_irq_test: Duration::from_millis(250),
        ps2_sendbyte: Duration::from_millis(200),
        ps2_sendbyte_reset: Duration::from_millis(1000),
        ps2_command: Duration::from_millis(500),
        ps2_reset: Duration::from_millis(4000),
        ps2_reset_tail: Duration::from_millis(100),
        ps2_poll: Duration::from_micros(50),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// `i8042_controller_selftest` retries this many times after the first
/// attempt (`do { .. } while (i++ < 5)`: six attempts in all).
pub const SELFTEST_RETRIES: u32 = 5;
/// `i8042_controller_init` reads CTR at most this many times looking for
/// two equal reads.
pub const CTR_READ_ATTEMPTS: u32 = 10;
/// `psmouse_resetafter`: out-of-sync packets before the mouse is
/// reconnected.
pub const PSMOUSE_RESETAFTER: u8 = 5;

/// Caller-supplied configuration: the module parameters and DMI quirks as
/// one [`Quirks`] set, where the two registers sit, the wait bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// `i8042.*` parameters and `SERIO_QUIRK_*` flags.
    pub quirks: Quirks,
    /// Byte offset of the data register in the caller's region.
    pub data_off: usize,
    /// Byte offset of the command/status register in the caller's region.
    pub cmd_off: usize,
    /// The wait bounds (tests shorten them).
    pub timeouts: Timeouts,
}

impl Config {
    /// Linux's defaults: no quirks, registers at `0` and `4` (ports `0x60`
    /// and `0x64` through a `PortWindow` based at `0x60`), `Timeouts::LINUX`.
    pub const LINUX: Self = Self {
        quirks: Quirks::NONE,
        data_off: DATA_OFF,
        cmd_off: CMD_OFF,
        timeouts: Timeouts::LINUX,
    };

    /// [`LINUX`](Self::LINUX) with `quirks` (what `i8042_pnp_init` ORs the
    /// DMI row into the module parameters).
    #[must_use]
    pub const fn with_quirks(self, quirks: Quirks) -> Self {
        Self { quirks, ..self }
    }

    /// `i8042_reset` as the flags select it.
    #[must_use]
    pub const fn reset_mode(&self) -> ResetMode {
        ResetMode::from_quirks(self.quirks)
    }

    #[inline(always)]
    const fn data(&self) -> Reg<u8> {
        Reg::new(self.data_off)
    }
    #[inline(always)]
    const fn cmd(&self) -> Reg<Status> {
        Reg::new(self.cmd_off)
    }
}

impl Default for Config {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Which interface a received byte came from (`I8042_KBD_PORT_NO`,
/// `I8042_AUX_PORT_NO`, `I8042_MUX_PORT_NO + n`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Port {
    /// The keyboard interface.
    Kbd,
    /// The AUX interface of a legacy (non-multiplexing) controller.
    Aux,
    /// AUX port `n` (0..4) of an active-multiplexing controller.
    Mux(u8),
}

/// A byte the controller delivered, as `i8042_handle_data` hands it to
/// `serio_interrupt`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Byte {
    /// The data byte (`0xfe` for a MUX error reported as timeout/parity).
    pub data: u8,
    /// Where it came from.
    pub port: Port,
    /// `SERIO_TIMEOUT` / `SERIO_PARITY`.
    pub flags: RxFlags,
}

impl Byte {
    /// As the PS/2 layer wants it.
    #[inline(always)]
    #[must_use]
    pub const fn rx(&self) -> RxByte {
        RxByte {
            data: self.data,
            flags: self.flags,
        }
    }
}

/// The pure part of `i8042_handle_data` + `i8042_handle_mux`: given the
/// status register and the data byte, where does the byte go and with
/// which flags?
///
/// `last_mux_port` stands in for Linux's "transmitted to this port within
/// the last 100 ms" rule for a MUX error with an unrecognised byte (Linux
/// `time_before(jiffies, last_transmit + HZ/10)`): the byte is attributed
/// to that port with no flags, else reported as a timeout.
#[inline]
#[must_use]
pub const fn classify(
    status: Status,
    data: u8,
    mux_present: bool,
    notimeout: bool,
    last_mux_port: Option<u8>,
) -> Byte {
    let aux = status.is_set(Status::AUXDATA);
    if mux_present && aux {
        let mut port = status.mux_port();
        let mut data = data;
        let mut flags = RxFlags::NONE;
        if status.is_set(Status::MUXERR) {
            match data {
                0xfc..=0xfe => {
                    flags.timeout = true;
                    data = 0xfe;
                }
                0xff => {
                    flags.parity = true;
                    data = 0xfe;
                }
                _ => {
                    if let Some(p) = last_mux_port {
                        port = p;
                    } else {
                        flags.timeout = true;
                        data = 0xfe;
                    }
                }
            }
        }
        return Byte {
            data,
            port: Port::Mux(port),
            flags,
        };
    }
    let flags = RxFlags {
        parity: status.is_set(Status::PARITY),
        timeout: status.is_set(Status::TIMEOUT) && !notimeout,
    };
    Byte {
        data,
        port: if aux { Port::Aux } else { Port::Kbd },
        flags,
    }
}

/// `i8042_interrupt`'s decision: is there a byte to take? (`IRQ_NONE`
/// otherwise.) A status of all ones is not data: the controller is gone.
#[inline(always)]
#[must_use]
pub const fn has_data(status: Status) -> bool {
    status.is_set(Status::OBF) && status.0 != 0xff
}

/// Outcome of the controller self test.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Selftest {
    /// `0x55` came back.
    Passed {
        /// Attempts it took (1 = first time).
        attempts: u32,
    },
    /// Every attempt answered something else; Linux on x86 "gives up on
    /// controller selftest, continuing anyway" (other architectures fail
    /// probe with `-EIO`).
    GaveUp {
        /// The last answer.
        last: u8,
    },
}

/// What `i8042_check_aux` found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AuxCheck {
    /// The loopback returned the byte (an AT-type controller does not).
    pub loop_ok: bool,
    /// The loopback completed without error but returned other data
    /// (`aux_loop_broken`): the IRQ test is skipped.
    pub loop_broken: bool,
    /// `I8042_CMD_AUX_TEST`'s answer when the loopback failed.
    pub aux_test: Option<u8>,
    /// `i8042_toggle_aux(false)` failed ("Is this a SiS?"); continued anyway.
    pub disable_failed: bool,
    /// The loopback byte arrived on the AUX interface while it was enabled
    /// (the polled form of the AUX IRQ delivery test); `None` when the test
    /// was skipped (`noloop`, broken loop).
    pub irq_test: Option<bool>,
}

/// What `probe` set up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Probe {
    /// The self test, if `RESET_ALWAYS` asked for one at probe.
    pub selftest: Option<Selftest>,
    /// CTR after `controller_init`.
    pub ctr: Ctr,
    /// The keyboard port is enabled (`!nokbd`).
    pub kbd: bool,
    /// The AUX port(s): `None` (absent or `noaux`), `Some(None)` legacy,
    /// `Some(Some(version))` multiplexed.
    pub aux: Option<Option<u8>>,
}

/// The i8042.
///
/// Owns the register handle and the state `i8042.c` keeps in statics: the
/// shadow of CTR (`i8042_ctr`), its value at probe (`i8042_initial_ctr`),
/// whether the chip translates, whether a MUX was found. One task drives
/// it; `poll` and the PS/2 ports both need `&mut`.
#[derive(Debug)]
pub struct Controller<M: Mmio> {
    regs: M,
    cfg: Config,
    ctr: Ctr,
    initial_ctr: Ctr,
    direct: bool,
    mux_present: bool,
    mux_version: u8,
    last_mux_port: Option<u8>,
    present: bool,
}

impl<M: Mmio> Controller<M> {
    /// Attach to the registers at `cfg.data_off` / `cfg.cmd_off` in `regs`.
    /// Touches nothing.
    #[must_use]
    pub const fn new(regs: M, cfg: Config) -> Self {
        Self {
            regs,
            cfg,
            ctr: Ctr(0),
            initial_ctr: Ctr(0),
            direct: cfg.quirks.contains(Quirks::DIRECT),
            mux_present: false,
            mux_version: 0,
            last_mux_port: None,
            present: false,
        }
    }

    /// The configuration.
    #[inline(always)]
    #[must_use]
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// The register handle.
    #[inline(always)]
    #[must_use]
    pub const fn mmio(&self) -> &M {
        &self.regs
    }
    /// The driver's shadow of the command byte (`i8042_ctr`).
    #[inline(always)]
    #[must_use]
    pub const fn ctr(&self) -> Ctr {
        self.ctr
    }
    /// CTR as `controller_init` found it (`i8042_initial_ctr`).
    #[inline(always)]
    #[must_use]
    pub const fn initial_ctr(&self) -> Ctr {
        self.initial_ctr
    }
    /// Is the keyboard interface non-translating (`i8042_direct`, after
    /// `controller_init` also when the BIOS left `XLATE` clear)? The
    /// keyboard layer's `translated` is the negation.
    #[inline(always)]
    #[must_use]
    pub const fn is_direct(&self) -> bool {
        self.direct
    }
    /// Was an active-multiplexing controller found (`i8042_mux_present`)?
    #[inline(always)]
    #[must_use]
    pub const fn mux_present(&self) -> bool {
        self.mux_present
    }
    /// The MUX version byte, if a MUX was found.
    #[inline(always)]
    #[must_use]
    pub const fn mux_version(&self) -> Option<u8> {
        if self.mux_present {
            Some(self.mux_version)
        } else {
            None
        }
    }
    /// Did `controller_check` find a controller (`i8042_present`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_present(&self) -> bool {
        self.present
    }

    // --- sync register access -------------------------------------------------

    /// Read the status register (`i8042_read_status`).
    #[inline(always)]
    pub fn read_status(&self) -> Status {
        self.regs.read(self.cfg.cmd())
    }
    /// Read the data register (`i8042_read_data`).
    #[inline(always)]
    pub fn read_data(&self) -> u8 {
        self.regs.read(self.cfg.data())
    }
    /// Write the data register (`i8042_write_data`).
    #[inline(always)]
    pub fn write_data(&self, v: u8) {
        self.regs.write(self.cfg.data(), v);
    }
    /// Write the command register (`i8042_write_command`).
    #[inline(always)]
    pub fn write_command(&self, v: u8) {
        self.regs.write(Reg::<u8>::new(self.cfg.cmd_off), v);
    }

    /// The data path: take one byte if the controller has one
    /// (`i8042_handle_data`). One status read, and if `OBF` one data
    /// read; never waits. The caller delivers the byte to the PS/2 layer
    /// of `byte.port`.
    #[inline]
    pub fn poll(&mut self) -> Option<Byte> {
        let status = self.read_status();
        if !has_data(status) {
            return None;
        }
        let data = self.read_data();
        let b = classify(
            status,
            data,
            self.mux_present,
            self.cfg.quirks.contains(Quirks::NOTIMEOUT),
            self.last_mux_port,
        );
        if let Port::Mux(p) = b.port {
            self.last_mux_port = Some(p);
        }
        Some(b)
    }

    // --- waits ---------------------------------------------------------------------

    /// `i8042_wait_write`: `IBF` clear.
    async fn wait_write<H: Hal>(&self, hal: &H) -> Result<()> {
        let t = &self.cfg.timeouts;
        wait_bit(
            hal,
            &self.regs,
            self.cfg.cmd(),
            Status::IBF,
            false,
            t.ctl,
            t.ctl_poll,
        )
        .await
        .map(|_| ())
        .map_err(|e| Error::from_wait(Wait::InputBufferEmpty, e))
    }

    /// `i8042_wait_read`: `OBF` set. Returns the status that satisfied it.
    async fn wait_read<H: Hal>(&self, hal: &H, cmd: Cmd) -> Result<Status> {
        let t = &self.cfg.timeouts;
        wait_bit(
            hal,
            &self.regs,
            self.cfg.cmd(),
            Status::OBF,
            true,
            t.ctl,
            t.ctl_poll,
        )
        .await
        .map_err(|e| Error::from_wait(Wait::OutputBufferFull { cmd }, e))
    }

    // --- control path --------------------------------------------------------------

    /// `i8042_flush`: discard whatever waits in the output buffer. Returns
    /// how many bytes went; [`Error::NoController`] after
    /// `I8042_BUFFER_SIZE` with `OBF` still set, [`Error::ControllerGone`]
    /// when the status reads all ones.
    pub async fn flush<H: Hal>(&self, hal: &H) -> Result<usize> {
        let mut count = 0;
        loop {
            let status = self.read_status();
            if status.is_all_ones() {
                return Err(Error::ControllerGone);
            }
            if !status.is_set(Status::OBF) {
                return Ok(count);
            }
            if count >= I8042_BUFFER_SIZE {
                return Err(Error::NoController);
            }
            count += 1;
            hal.sleep(self.cfg.timeouts.flush_delay).await;
            let data = self.read_data();
            log!(
                hal,
                Debug,
                "i8042: {data:#04x} <- i8042 (flush, {})",
                if status.is_set(Status::AUXDATA) {
                    "aux"
                } else {
                    "kbd"
                }
            );
        }
    }

    /// `__i8042_command`: write the opcode, send `cmd.params()` bytes from
    /// `param`, read `cmd.results()` bytes back into `param`. `AUX_LOOP`
    /// is refused under `NOLOOP` and fails when the byte comes back
    /// without `AUXDATA` ([`Error::AuxLoop`]).
    pub async fn command<H: Hal>(&self, hal: &H, cmd: Cmd, param: &mut [u8]) -> Result<()> {
        let need = cmd.params().max(cmd.results());
        if param.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: param.len(),
            }
            .into());
        }
        if self.cfg.quirks.contains(Quirks::NOLOOP) && cmd == Cmd::AUX_LOOP {
            return Err(Error::AuxLoop);
        }
        self.wait_write(hal).await?;
        log!(
            hal,
            Debug,
            "i8042: {:#04x} -> i8042 (command)",
            cmd.opcode()
        );
        self.write_command(cmd.opcode());
        for &p in &param[..cmd.params()] {
            self.wait_write(hal).await?;
            log!(hal, Debug, "i8042: {p:#04x} -> i8042 (parameter)");
            self.write_data(p);
        }
        for r in &mut param[..cmd.results()] {
            let status = self.wait_read(hal, cmd).await?;
            if cmd == Cmd::AUX_LOOP && !status.is_set(Status::AUXDATA) {
                log!(hal, Debug, "i8042:      -- i8042 (auxerr)");
                return Err(Error::AuxLoop);
            }
            *r = self.read_data();
            log!(hal, Debug, "i8042: {:#04x} <- i8042 (return)", *r);
        }
        Ok(())
    }

    /// `i8042_kbd_write`: a byte to the keyboard.
    pub async fn kbd_write<H: Hal>(&self, hal: &H, byte: u8) -> Result<()> {
        self.wait_write(hal).await?;
        log!(hal, Debug, "i8042: {byte:#04x} -> i8042 (kbd-data)");
        self.write_data(byte);
        Ok(())
    }

    /// `i8042_aux_write`: a byte to the mouse, through `AUX_SEND` on a
    /// legacy controller or `MUX_SEND + port` on a multiplexing one
    /// (`port` is ignored without a MUX).
    pub async fn aux_write<H: Hal>(&mut self, hal: &H, port: Option<u8>, byte: u8) -> Result<()> {
        let mut p = [byte];
        let cmd = match (self.mux_present, port) {
            (true, Some(n)) => {
                if n >= I8042_NUM_MUX_PORTS {
                    return Err(Invalid::MuxPort(n).into());
                }
                self.last_mux_port = Some(n);
                Cmd::MUX_SEND.mux(n)
            }
            _ => Cmd::AUX_SEND,
        };
        self.command(hal, cmd, &mut p).await
    }

    /// `i8042_controller_check`: flush; a buffer that never empties means
    /// no controller (`-ENODEV`).
    pub async fn controller_check<H: Hal>(&mut self, hal: &H) -> Result<()> {
        match self.flush(hal).await {
            Ok(_) => {
                self.present = true;
                Ok(())
            }
            Err(e) => {
                log!(hal, Info, "i8042: No controller found");
                Err(e)
            }
        }
    }

    /// `i8042_controller_selftest`: `CTL_TEST` until it answers `0x55`,
    /// up to [`SELFTEST_RETRIES`] retries 50 ms apart. A controller that
    /// never answers is an error (`-ENODEV`); one that keeps answering
    /// wrong is [`Selftest::GaveUp`] (what Linux does on x86).
    pub async fn controller_selftest<H: Hal>(&self, hal: &H) -> Result<Selftest> {
        let mut param = [0u8];
        let mut i = 0;
        loop {
            if let Err(e) = self.command(hal, Cmd::CTL_TEST, &mut param).await {
                log!(hal, Error, "i8042: i8042 controller selftest timeout");
                return Err(e);
            }
            if param[0] == I8042_RET_CTL_TEST {
                return Ok(Selftest::Passed { attempts: i + 1 });
            }
            log!(
                hal,
                Debug,
                "i8042: i8042 controller selftest: {:#x} != {:#x}",
                param[0],
                I8042_RET_CTL_TEST
            );
            hal.sleep(self.cfg.timeouts.selftest_retry).await;
            if i >= SELFTEST_RETRIES {
                log!(
                    hal,
                    Info,
                    "i8042: giving up on controller selftest, continuing anyway..."
                );
                return Ok(Selftest::GaveUp { last: param[0] });
            }
            i += 1;
        }
    }

    /// `i8042_controller_init`: read a stable CTR, disable the keyboard
    /// interface and its interrupt, handle the keylock, decide on
    /// translation, write CTR back, flush. Returns the CTR written.
    pub async fn controller_init<H: Hal>(&mut self, hal: &H) -> Result<Ctr> {
        let mut ctr = [0u8; 2];
        let mut n = 0u32;
        loop {
            if n >= CTR_READ_ATTEMPTS {
                log!(hal, Error, "i8042: Unable to get stable CTR read");
                return Err(Error::UnstableCtr);
            }
            if n != 0 {
                hal.sleep(self.cfg.timeouts.ctr_reread_delay).await;
            }
            let slot = (n % 2) as usize;
            if let Err(e) = self
                .command(hal, Cmd::CTL_RCTR, &mut ctr[slot..=slot])
                .await
            {
                log!(hal, Error, "i8042: Can't read CTR while initializing i8042");
                return Err(e);
            }
            n += 1;
            if n >= 2 && ctr[0] == ctr[1] {
                break;
            }
        }
        self.initial_ctr = Ctr(ctr[0]);
        let mut c = Ctr(ctr[0]).with(Ctr::KBDDIS, 1).without(Ctr::KBDINT);

        // Keylock.
        if !self.read_status().is_set(Status::KEYLOCK) {
            if self.cfg.quirks.contains(Quirks::UNLOCK) {
                c = c.with(Ctr::IGNKEYLOCK, 1);
            } else {
                log!(hal, Warn, "i8042: Warning: Keylock active");
            }
        }

        // "If the chip is configured into nontranslated mode by the BIOS,
        // don't bother enabling translating and be happy."
        if !c.is_set(Ctr::XLATE) {
            self.direct = true;
        }
        if self.direct {
            c = c.without(Ctr::XLATE);
        }

        self.ctr = c;
        let mut p = [c.0];
        if let Err(e) = self.command(hal, Cmd::CTL_WCTR, &mut p).await {
            log!(
                hal,
                Error,
                "i8042: Can't write CTR while initializing i8042"
            );
            return Err(e);
        }
        // Flush whatever accumulated while the keyboard port was disabled.
        let _ = self.flush(hal).await;
        Ok(c)
    }

    /// Write the CTR shadow (`i8042_command(&i8042_ctr, I8042_CMD_CTL_WCTR)`).
    async fn write_ctr<H: Hal>(&self, hal: &H) -> Result<()> {
        let mut p = [self.ctr.0];
        self.command(hal, Cmd::CTL_WCTR, &mut p).await
    }

    /// `i8042_toggle_aux`: enable or disable the AUX interface by command
    /// and wait for `CTR.AUXDIS` to agree.
    pub async fn toggle_aux<H: Hal>(&self, hal: &H, on: bool) -> Result<()> {
        let mut param = [0u8];
        self.command(
            hal,
            if on {
                Cmd::AUX_ENABLE
            } else {
                Cmd::AUX_DISABLE
            },
            &mut param,
        )
        .await?;
        let t = self.cfg.timeouts;
        // "some chips need some time to set the I8042_CTR_AUXDIS bit":
        // 100 × (udelay(50), read CTR, compare).
        let deadline = hal.now() + t.aux_toggle;
        loop {
            hal.sleep(t.aux_toggle_poll).await;
            let mut p = [0u8];
            self.command(hal, Cmd::CTL_RCTR, &mut p).await?;
            if Ctr(p[0]).is_set(Ctr::AUXDIS) != on {
                return Ok(());
            }
            if hal.now() >= deadline {
                return Err(Error::timed_out(
                    Wait::AuxToggle,
                    pure_hw::Timeout {
                        after: t.aux_toggle,
                    },
                ));
            }
        }
    }

    /// `i8042_check_aux`: "as much paranoia as it can at detecting the
    /// presence of an AUX interface". Loopback `0x5a`; if that fails, the
    /// interface test must answer 0, `0xfa` or `0xff`; the interface must
    /// toggle; then, unless `NOLOOP` or the loop is broken, the IRQ
    /// delivery test: enable the port, loop back `0xa5` without reading
    /// it, and see it arrive on the AUX interface within 250 ms (Linux
    /// waits for the IRQ; here the byte is polled). The interface is
    /// disabled again at the end. `Err` means no AUX port.
    pub async fn check_aux<H: Hal>(&mut self, hal: &H) -> Result<AuxCheck> {
        let _ = self.flush(hal).await;
        let mut r = AuxCheck {
            loop_ok: false,
            loop_broken: false,
            aux_test: None,
            disable_failed: false,
            irq_test: None,
        };

        let mut param = [0x5a];
        let lp = self.command(hal, Cmd::AUX_LOOP, &mut param).await;
        if lp.is_err() || param[0] != 0x5a {
            // External connection test: 0x00 ok, 0x01-0x03 stuck, 0xff general
            // error, 0xfa "no error on some notebooks which ignore the spec".
            let mut p = [0u8];
            self.command(hal, Cmd::AUX_TEST, &mut p).await?;
            r.aux_test = Some(p[0]);
            if p[0] != 0 && p[0] != 0xfa && p[0] != 0xff {
                return Err(Error::NoDevice { got: [p[0], 0] });
            }
            if lp.is_ok() {
                r.loop_broken = true;
            }
        } else {
            r.loop_ok = true;
        }

        // Bit assignment test: filters out PS/2 i8042's in AT mode.
        if self.toggle_aux(hal, false).await.is_err() {
            log!(
                hal,
                Warn,
                "i8042: Failed to disable AUX port, but continuing anyway... Is this a SiS?"
            );
            log!(
                hal,
                Warn,
                "i8042: If AUX port is really absent please use the 'i8042.noaux' option"
            );
            r.disable_failed = true;
        }
        self.toggle_aux(hal, true).await?;

        if self.cfg.quirks.contains(Quirks::KBDRESET) {
            log!(
                hal,
                Warn,
                "i8042: Attempting to reset device connected to KBD port"
            );
            let _ = self.kbd_write(hal, 0xff).await;
        }

        let result = if self.cfg.quirks.contains(Quirks::NOLOOP) || r.loop_broken {
            // "Without LOOP command we can't test AUX IRQ delivery. Assume
            // the port is working and hope we are right."
            Ok(())
        } else {
            self.aux_irq_test(hal, &mut r).await
        };

        // Disable the interface.
        self.ctr = self.ctr.with(Ctr::AUXDIS, 1).without(Ctr::AUXINT);
        self.write_ctr(hal).await?;
        result.map(|()| r)
    }

    /// The polled form of the AUX IRQ delivery test inside `i8042_check_aux`.
    async fn aux_irq_test<H: Hal>(&mut self, hal: &H, r: &mut AuxCheck) -> Result<()> {
        self.enable_aux_port(hal).await?;
        let mut param = [0xa5];
        self.command(hal, Cmd::AUX_LOOP.with_results(0), &mut param)
            .await?;
        let t = self.cfg.timeouts;
        let got = wait_for(hal, t.aux_irq_test, t.ctl_poll, || {
            let status = self.read_status();
            if !status.is_set(Status::OBF) {
                return None;
            }
            let data = self.read_data();
            Some(status.is_set(Status::AUXDATA) && data == 0xa5)
        })
        .await;
        if got == Ok(true) {
            r.irq_test = Some(true);
            return Ok(());
        }
        // "AUX IRQ was never delivered so we need to flush the
        // controller to get rid of the byte we put there"
        log!(hal, Debug, "i8042:      -- i8042 (aux irq test timeout)");
        r.irq_test = Some(false);
        let _ = self.flush(hal).await;
        Err(Error::timed_out(
            Wait::AuxIrqTest,
            pure_hw::Timeout {
                after: t.aux_irq_test,
            },
        ))
    }

    /// `i8042_set_mux_mode`: the three-byte loopback handshake that puts
    /// an active-multiplexing controller into multiplexed (`0xf0 0x56
    /// 0xa4`) or legacy (`0xf0 0xf6 0xa5`) mode. Returns the version byte
    /// the third loopback answers with. `Err` means no MUX (including the
    /// `0xac` "USB Legacy emulation interference" answer).
    pub async fn set_mux_mode<H: Hal>(&mut self, hal: &H, multiplex: bool) -> Result<u8> {
        let _ = self.flush(hal).await;
        let mut p = [0xf0];
        self.command(hal, Cmd::AUX_LOOP, &mut p).await?;
        if p[0] != 0xf0 {
            return Err(Error::NoDevice { got: [p[0], 0] });
        }
        let val = if multiplex { 0x56 } else { 0xf6 };
        p = [val];
        self.command(hal, Cmd::AUX_LOOP, &mut p).await?;
        if p[0] != val {
            return Err(Error::NoDevice { got: [p[0], 0] });
        }
        let val = if multiplex { 0xa4 } else { 0xa5 };
        p = [val];
        self.command(hal, Cmd::AUX_LOOP, &mut p).await?;
        if p[0] == val || p[0] == 0xac {
            return Err(Error::NoDevice { got: [p[0], 0] });
        }
        Ok(p[0])
    }

    /// `i8042_check_mux`: detect a MUX, then disable all its ports by
    /// disabling AUX. `Ok(Some(version))` when found, `Ok(None)` when not.
    pub async fn check_mux<H: Hal>(&mut self, hal: &H) -> Result<Option<u8>> {
        let Ok(version) = self.set_mux_mode(hal, true).await else {
            return Ok(None);
        };
        log!(
            hal,
            Info,
            "i8042: Detected active multiplexing controller, rev {}.{}",
            (version >> 4) & 0xf,
            version & 0xf
        );
        self.ctr = self.ctr.with(Ctr::AUXDIS, 1).without(Ctr::AUXINT);
        if let Err(e) = self.write_ctr(hal).await {
            log!(
                hal,
                Error,
                "i8042: Failed to disable AUX port, can't use MUX"
            );
            return Err(e);
        }
        self.mux_present = true;
        self.mux_version = version;
        Ok(Some(version))
    }

    /// `i8042_enable_kbd_port`: clear `KBDDIS`, set `KBDINT`.
    pub async fn enable_kbd_port<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let old = self.ctr;
        self.ctr = self.ctr.without(Ctr::KBDDIS).with(Ctr::KBDINT, 1);
        if let Err(e) = self.write_ctr(hal).await {
            self.ctr = old.with(Ctr::KBDDIS, 1).without(Ctr::KBDINT);
            log!(hal, Error, "i8042: Failed to enable KBD port");
            return Err(e);
        }
        Ok(())
    }

    /// `i8042_enable_aux_port`: clear `AUXDIS`, set `AUXINT`.
    pub async fn enable_aux_port<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let old = self.ctr;
        self.ctr = self.ctr.without(Ctr::AUXDIS).with(Ctr::AUXINT, 1);
        if let Err(e) = self.write_ctr(hal).await {
            self.ctr = old.with(Ctr::AUXDIS, 1).without(Ctr::AUXINT);
            log!(hal, Error, "i8042: Failed to enable AUX port");
            return Err(e);
        }
        Ok(())
    }

    /// `i8042_enable_mux_ports`: `MUX_PFX + n`, `AUX_ENABLE` for each of
    /// the four ports, then the AUX port.
    pub async fn enable_mux_ports<H: Hal>(&mut self, hal: &H) -> Result<()> {
        let mut param = [0u8];
        for i in 0..I8042_NUM_MUX_PORTS {
            let _ = self.command(hal, Cmd::MUX_PFX.mux(i), &mut param).await;
            let _ = self.command(hal, Cmd::AUX_ENABLE, &mut param).await;
        }
        self.enable_aux_port(hal).await
    }

    /// `i8042_port_close` for the keyboard: set `KBDDIS`, clear `KBDINT`.
    pub async fn disable_kbd_port<H: Hal>(&mut self, hal: &H) -> Result<()> {
        self.ctr = self.ctr.with(Ctr::KBDDIS, 1).without(Ctr::KBDINT);
        self.write_ctr(hal).await
    }

    /// `i8042_port_close` for AUX: set `AUXDIS`, clear `AUXINT`.
    pub async fn disable_aux_port<H: Hal>(&mut self, hal: &H) -> Result<()> {
        self.ctr = self.ctr.with(Ctr::AUXDIS, 1).without(Ctr::AUXINT);
        self.write_ctr(hal).await
    }

    /// `i8042_controller_reset`: flush, disable both interfaces, leave MUX
    /// mode, self-test if the reset mode wants it, restore the BIOS's CTR.
    pub async fn controller_reset<H: Hal>(&mut self, hal: &H, s2r_wants_reset: bool) {
        let _ = self.flush(hal).await;
        self.ctr = self
            .ctr
            .with(Ctr::KBDDIS, 1)
            .with(Ctr::AUXDIS, 1)
            .without(Ctr::KBDINT)
            .without(Ctr::AUXINT);
        if self.write_ctr(hal).await.is_err() {
            log!(hal, Warn, "i8042: Can't write CTR while resetting");
        }
        if self.mux_present {
            let _ = self.set_mux_mode(hal, false).await;
        }
        if self.cfg.reset_mode().wants_selftest(s2r_wants_reset) {
            let _ = self.controller_selftest(hal).await;
        }
        let mut p = [self.initial_ctr.0];
        if self.command(hal, Cmd::CTL_WCTR, &mut p).await.is_err() {
            log!(hal, Warn, "i8042: Can't restore CTR");
        }
    }

    /// `i8042_init` + `i8042_probe`: check, (self-test under
    /// `RESET_ALWAYS`), init, set up AUX (`i8042_setup_aux`: check, MUX
    /// unless `NOMUX`, enable) unless `NOAUX`, set up the keyboard
    /// (`i8042_setup_kbd`) unless `NOKBD`. An absent AUX port is not an
    /// error (`-ENODEV` is tolerated); a keyboard enable failure resets
    /// the controller and fails.
    pub async fn probe<H: Hal>(&mut self, hal: &H) -> Result<Probe> {
        self.controller_check(hal).await?;
        let selftest = if self.cfg.reset_mode() == ResetMode::Always {
            Some(self.controller_selftest(hal).await?)
        } else {
            None
        };
        let ctr = self.controller_init(hal).await?;
        let mut aux = None;
        if !self.cfg.quirks.contains(Quirks::NOAUX) {
            match self.setup_aux(hal).await {
                Ok(a) => aux = Some(a),
                Err(e) if e.is_controller_failure() => {
                    self.controller_reset(hal, false).await;
                    return Err(e);
                }
                Err(_) => {}
            }
        }
        let mut kbd = false;
        if !self.cfg.quirks.contains(Quirks::NOKBD) {
            if let Err(e) = self.enable_kbd_port(hal).await {
                self.controller_reset(hal, false).await;
                return Err(e);
            }
            kbd = true;
        }
        Ok(Probe {
            selftest,
            ctr,
            kbd,
            aux,
        })
    }

    /// `i8042_setup_aux`: `Ok(None)` legacy AUX enabled, `Ok(Some(v))` MUX
    /// ports enabled.
    async fn setup_aux<H: Hal>(&mut self, hal: &H) -> Result<Option<u8>> {
        self.check_aux(hal).await?;
        let mux = if self.cfg.quirks.contains(Quirks::NOMUX) {
            None
        } else {
            self.check_mux(hal).await?
        };
        match mux {
            None => self.enable_aux_port(hal).await.map(|()| None),
            Some(v) => self.enable_mux_ports(hal).await.map(|()| Some(v)),
        }
    }

    /// A PS/2 port view of the keyboard interface.
    pub fn kbd_port(&mut self) -> KbdPort<'_, M> {
        KbdPort { ctrl: self }
    }
    /// A PS/2 port view of the AUX interface (`mux` selects the MUX port on
    /// a multiplexing controller; ignored otherwise).
    pub fn aux_port(&mut self, mux: Option<u8>) -> AuxPort<'_, M> {
        AuxPort { ctrl: self, mux }
    }
}

/// The keyboard interface as a [`Ps2Port`]: `write` is `i8042_kbd_write`,
/// `read` is `poll` keeping keyboard bytes and dropping the rest (a caller
/// with both devices live routes bytes itself from `Controller::poll`).
#[derive(Debug)]
pub struct KbdPort<'a, M: Mmio> {
    ctrl: &'a mut Controller<M>,
}

impl<M: Mmio, H: Hal> Ps2Port<H> for KbdPort<'_, M> {
    fn write(&mut self, hal: &H, byte: u8) -> impl Future<Output = Result<()>> {
        self.ctrl.kbd_write(hal, byte)
    }
    fn read(&mut self, _hal: &H) -> Option<RxByte> {
        let b = self.ctrl.poll()?;
        (b.port == Port::Kbd).then(|| b.rx())
    }
}

/// The AUX interface as a [`Ps2Port`]: `write` is `i8042_aux_write`,
/// `read` is `poll` keeping this port's bytes.
#[derive(Debug)]
pub struct AuxPort<'a, M: Mmio> {
    ctrl: &'a mut Controller<M>,
    mux: Option<u8>,
}

impl<M: Mmio, H: Hal> Ps2Port<H> for AuxPort<'_, M> {
    fn write(&mut self, hal: &H, byte: u8) -> impl Future<Output = Result<()>> {
        self.ctrl.aux_write(hal, self.mux, byte)
    }
    fn read(&mut self, _hal: &H) -> Option<RxByte> {
        let b = self.ctrl.poll()?;
        let mine = match (b.port, self.mux, self.ctrl.mux_present) {
            (Port::Aux, _, false) | (Port::Mux(_), None, true) => true,
            (Port::Mux(p), Some(m), true) => p == m,
            _ => false,
        };
        mine.then(|| b.rx())
    }
}

impl core::fmt::Display for Port {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Port::Kbd => f.write_str("kbd"),
            Port::Aux => f.write_str("aux"),
            Port::Mux(n) => write!(f, "mux{n}"),
        }
    }
}

/// Which quirk disables a port (for a caller deciding what to probe).
#[must_use]
pub const fn port_disabled(quirks: Quirks, port: Port) -> Option<Unsupported> {
    let off = match port {
        Port::Kbd => quirks.contains(Quirks::NOKBD),
        Port::Aux | Port::Mux(_) => quirks.contains(Quirks::NOAUX),
    };
    if off {
        Some(Unsupported::PortDisabled)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classify_matches_handle_data() {
        let s = Status(0).with(Status::OBF, 1);
        let b = classify(s, 0x1c, false, false, None);
        assert_eq!(b.port, Port::Kbd);
        assert_eq!(b.flags, RxFlags::NONE);
        let s = s.with(Status::AUXDATA, 1).with(Status::TIMEOUT, 1);
        let b = classify(s, 0x08, false, false, None);
        assert_eq!(b.port, Port::Aux);
        assert!(b.flags.timeout && !b.flags.parity);
        assert!(!classify(s, 0x08, false, true, None).flags.timeout);
        // MUX: port from bits 6..8, errors mapped.
        let s = Status(0x01 | 0x20 | 0x80);
        let b = classify(s, 0x08, true, false, None);
        assert_eq!(b.port, Port::Mux(2));
        let s = Status(0x01 | 0x20 | 0x04 | 0x40);
        let b = classify(s, 0xfd, true, false, None);
        assert_eq!((b.port, b.data), (Port::Mux(1), 0xfe));
        assert!(b.flags.timeout);
        let b = classify(s, 0xff, true, false, None);
        assert!(b.flags.parity);
        let b = classify(s, 0x12, true, false, Some(3));
        assert_eq!(
            (b.port, b.data, b.flags),
            (Port::Mux(3), 0x12, RxFlags::NONE)
        );
        let b = classify(s, 0x12, true, false, None);
        assert!(b.flags.timeout);
        assert!(has_data(Status(0x01)) && !has_data(Status(0xff)) && !has_data(Status(0x14)));
        assert_eq!(Timeouts::LINUX.ctl, Duration::from_millis(500));
        assert_eq!(Config::LINUX.reset_mode(), ResetMode::OnS2ram);
        assert_eq!(
            port_disabled(Quirks::NOKBD, Port::Kbd),
            Some(Unsupported::PortDisabled)
        );
        assert_eq!(port_disabled(Quirks::NOKBD, Port::Aux), None);
    }
}

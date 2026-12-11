//! The controller: `drivers/input/serio/i8042.c` without the serio bus,
//! the IRQ plumbing and the platform glue.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Controller::new`] | the static state of `i8042.c` (touches nothing) |
//! | [`IrqHandle::take_irq`] + [`Controller::on_irq`], or [`Controller::poll`] | `i8042_interrupt` / `i8042_handle_data` (the byte, its port and flags; the serio delivery is the caller's) |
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
//! Everything that waits is an `async fn` over `H: Sleep + Diag` whose only
//! `Pending` comes from `Sleep::sleep`, bounded by [`Timeouts`]; every
//! retry count is in [`Retries`].

use core::time::Duration;

use hw::time::{ms, us};
use hw::{Bound, Diag, Mmio, Reg, Sleep, ignore, log, wait};

use crate::error::{Error, Fault, Invalid, Result, Step, Unsupported, Wait, is_controller_failure};
use crate::ps2::{Ps2Port, RxByte, RxFlags};
use crate::quirks::{Quirks, ResetMode};
use crate::regs::{
    CMD_OFF, Ctr, DATA_OFF, I8042_BUFFER_SIZE, I8042_CTL_TIMEOUT, I8042_NUM_MUX_PORTS,
    I8042_RET_CTL_TEST, Status,
};
use crate::wire::Cmd;

/// Every bounded wait and fixed delay the control path performs, with
/// Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// `IBF` to clear / `OBF` to set (`i8042_wait_write` / `i8042_wait_read`:
    /// `I8042_CTL_TIMEOUT` × `udelay(50)` = 500 ms, polled every 50 µs).
    pub ctl: Bound,
    /// Pause between flushed bytes (`i8042_flush`: `udelay(50)`).
    pub flush_delay: Duration,
    /// Pause between self-test attempts (`i8042_controller_selftest`: `msleep(50)`).
    pub selftest_retry: Duration,
    /// Pause between CTR re-reads (`i8042_controller_init`: `udelay(50)`).
    pub ctr_reread_delay: Duration,
    /// `CTR.AUXDIS` to follow an AUX enable/disable (`i8042_toggle_aux`:
    /// 100 × `udelay(50)` = 5 ms).
    pub aux_toggle: Bound,
    /// The loopback byte of the AUX IRQ test (`i8042_check_aux`: 250 ms).
    pub aux_irq_test: Bound,
    /// A device's ACK to a byte (`__ps2_command`: 200 ms). The poll is how
    /// often the port is read while a PS/2 command waits (Linux sleeps on
    /// a wait queue; 50 µs here), for this and the three below.
    pub ps2_sendbyte: Bound,
    /// A device's ACK to `RESET_BAT` ("Synaptics perform the reset before
    /// ACKing": 1000 ms).
    pub ps2_sendbyte_reset: Bound,
    /// A device's response (`__ps2_command`: 500 ms).
    pub ps2_command: Bound,
    /// The response to `RESET_BAT` (4000 ms).
    pub ps2_reset: Bound,
    /// The second response byte of `RESET_BAT` once the first arrived
    /// (`ps2_adjust_timeout`: 100 ms).
    pub ps2_reset_tail: Duration,
}

impl Timeouts {
    /// The Linux values.
    pub const LINUX: Self = Self {
        ctl: Bound::new(us(50 * I8042_CTL_TIMEOUT as u64), us(50)),
        flush_delay: us(50),
        selftest_retry: ms(50),
        ctr_reread_delay: us(50),
        aux_toggle: Bound::new(ms(5), us(50)),
        aux_irq_test: Bound::new(ms(250), us(50)),
        ps2_sendbyte: Bound::new(ms(200), us(50)),
        ps2_sendbyte_reset: Bound::new(ms(1000), us(50)),
        ps2_command: Bound::new(ms(500), us(50)),
        ps2_reset: Bound::new(ms(4000), us(50)),
        ps2_reset_tail: ms(100),
    };
}

/// Every retry count and loop bound the control path uses, with Linux's
/// values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Retries {
    /// `i8042_controller_selftest` retries this many times after the
    /// first attempt (`do { .. } while (i++ < 5)`: six attempts in all).
    pub selftest: u32,
    /// `i8042_controller_init` reads CTR at most this many times looking
    /// for two equal reads (`n < 10`).
    pub ctr_reads: u32,
    /// `i8042_flush` gives up after this many bytes with `OBF` still set
    /// (`I8042_BUFFER_SIZE`).
    pub flush_bytes: usize,
    /// `__ps2_command` sends each byte at most this many times while the
    /// device NAKs (`ps2_do_sendbyte(.., 2)`).
    pub ps2_send_attempts: u32,
}

impl Retries {
    /// The Linux values.
    pub const LINUX: Self = Self {
        selftest: 5,
        ctr_reads: 10,
        flush_bytes: I8042_BUFFER_SIZE,
        ps2_send_attempts: 2,
    };
}

/// Caller-supplied configuration: the module parameters and DMI quirks as
/// one [`Quirks`] set, where the two registers sit, the wait bounds and
/// retry counts. The PS/2 layer ([`crate::ps2`], [`crate::atkbd`],
/// [`crate::psmouse`]) reads its bounds and retries from the same value.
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
    /// The retry counts.
    pub retries: Retries,
}

impl Config {
    /// Linux's defaults: no quirks, registers at `0` and `4` (ports `0x60`
    /// and `0x64` through a `PortWindow` based at `0x60`),
    /// `Timeouts::LINUX`, `Retries::LINUX`.
    pub const LINUX: Self = Self {
        quirks: Quirks::NONE,
        data_off: DATA_OFF,
        cmd_off: CMD_OFF,
        timeouts: Timeouts::LINUX,
        retries: Retries::LINUX,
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
    const fn status(&self) -> Reg<Status> {
        Reg::new(self.cmd_off)
    }
    #[inline(always)]
    const fn command(&self) -> Reg<u8> {
        Reg::new(self.cmd_off)
    }
}

/// What the control path found out about the controller, kept apart from
/// the configured [`Quirks`] so a caller can always tell configuration
/// from observation (the quirks are never changed after attach).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Detected {
    /// `controller_check` found a controller (`i8042_present`).
    pub present: bool,
    /// `controller_init` found the BIOS left `CTR.XLATE` clear, so the
    /// keyboard interface does not translate even without `DIRECT`
    /// ("If the chip is configured into nontranslated mode by the BIOS,
    /// don't bother enabling translating and be happy").
    pub bios_direct: bool,
    /// `check_mux` found an active-multiplexing controller: its version
    /// byte (`i8042_mux_present`).
    pub mux: Option<u8>,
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

/// What one interrupt (or one poll) found: the status register and, when
/// `OBF` was set, the data byte it read. Plain data, taken with no `hal`
/// ([`IrqHandle::take_irq`]) and applied by the owner of the controller
/// ([`Controller::on_irq`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// The status register as read.
    pub status: Status,
    /// The data byte, when `status` said one was waiting (`OBF`, and not
    /// all ones).
    pub data: Option<u8>,
}

/// The interrupt-side view of the controller: the register handle and the
/// two offsets, `Clone` when `M` is. `i8042_interrupt` reads the status
/// and, if `OBF`, the data byte; that read is the acknowledge.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    regs: M,
    data: Reg<u8>,
    status: Reg<Status>,
}

impl<M: Mmio> IrqHandle<M> {
    /// `i8042_interrupt`'s register half: one status read, and one data
    /// read if a byte waits. Never waits, never logs.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        let status = self.regs.read(self.status);
        let data = has_data(status).then(|| self.regs.read(self.data));
        Irq { status, data }
    }
}

/// The i8042.
///
/// Owns the register handle and the state `i8042.c` keeps in statics: the
/// shadow of CTR (`i8042_ctr`), its value at probe (`i8042_initial_ctr`),
/// what was [`Detected`]. One task drives it; `on_irq`/`poll` and the PS/2
/// ports both need `&mut`.
#[derive(Debug)]
pub struct Controller<M: Mmio> {
    regs: M,
    cfg: Config,
    ctr: Ctr,
    initial_ctr: Ctr,
    det: Detected,
    last_mux_port: Option<u8>,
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
            det: Detected {
                present: false,
                bios_direct: false,
                mux: None,
            },
            last_mux_port: None,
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
    /// What the control path has found so far.
    #[inline(always)]
    #[must_use]
    pub const fn detected(&self) -> &Detected {
        &self.det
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
    /// Is the keyboard interface non-translating (`i8042_direct`: the
    /// `DIRECT` quirk, or after `controller_init` a BIOS that left `XLATE`
    /// clear)? The keyboard layer's `translated` is the negation.
    #[inline(always)]
    #[must_use]
    pub const fn is_direct(&self) -> bool {
        self.cfg.quirks.contains(Quirks::DIRECT) || self.det.bios_direct
    }
    /// Was an active-multiplexing controller found (`i8042_mux_present`)?
    #[inline(always)]
    #[must_use]
    pub const fn mux_present(&self) -> bool {
        self.det.mux.is_some()
    }
    /// The MUX version byte, if a MUX was found.
    #[inline(always)]
    #[must_use]
    pub const fn mux_version(&self) -> Option<u8> {
        self.det.mux
    }
    /// Did `controller_check` find a controller (`i8042_present`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_present(&self) -> bool {
        self.det.present
    }

    // --- sync register access -------------------------------------------------

    /// Read the status register (`i8042_read_status`).
    #[inline(always)]
    pub fn read_status(&self) -> Status {
        self.regs.read(self.cfg.status())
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
        self.regs.write(self.cfg.command(), v);
    }

    /// The interrupt-side handle: a clone of the register handle and the
    /// two offsets, for a caller that reads the controller from its IRQ
    /// handler and applies the result here with [`on_irq`](Self::on_irq).
    #[must_use]
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            regs: self.regs.clone(),
            data: self.cfg.data(),
            status: self.cfg.status(),
        }
    }

    /// Apply what an interrupt read (`i8042_handle_data`): classify the
    /// byte by port and flags with what this controller knows (MUX, the
    /// last MUX port written, `NOTIMEOUT`). `None` when no byte was taken.
    #[inline]
    pub fn on_irq(&mut self, irq: Irq) -> Option<Byte> {
        let data = irq.data?;
        let b = classify(
            irq.status,
            data,
            self.det.mux.is_some(),
            self.cfg.quirks.contains(Quirks::NOTIMEOUT),
            self.last_mux_port,
        );
        if let Port::Mux(p) = b.port {
            self.last_mux_port = Some(p);
        }
        Some(b)
    }

    /// The data path in one call, for a caller that polls rather than
    /// splitting the interrupt read from its application: take one byte if
    /// the controller has one (one status read, and if `OBF` one data
    /// read; never waits). The caller delivers the byte to the PS/2 layer
    /// of `byte.port`.
    #[inline]
    pub fn poll(&mut self) -> Option<Byte> {
        let status = self.read_status();
        let data = has_data(status).then(|| self.read_data());
        self.on_irq(Irq { status, data })
    }

    /// [`poll`](Self::poll) that tells an empty buffer from a controller
    /// that no longer answers: [`Error::Gone`] when the status reads all
    /// ones (`i8042_flush`'s and `i8042_interrupt`'s check), so a PS/2
    /// exchange stops at once instead of waiting out its bound.
    #[inline]
    pub fn try_poll(&mut self) -> Result<Option<Byte>> {
        let status = self.read_status();
        if status.is_all_ones() {
            return Err(Error::Gone);
        }
        let data = has_data(status).then(|| self.read_data());
        Ok(self.on_irq(Irq { status, data }))
    }

    // --- waits ---------------------------------------------------------------------

    /// `i8042_wait_write`: `IBF` clear.
    async fn wait_write<H: Sleep + Diag>(&self, hal: &H) -> Result<()> {
        let to = self.cfg.timeouts.ctl;
        let st = self.cfg.status();
        wait::bit(
            hal,
            Wait::InputBufferEmpty,
            &self.regs,
            st,
            Status::IBF,
            false,
            to,
        )
        .await?;
        Ok(())
    }

    /// `i8042_wait_read`: `OBF` set. Returns the status that satisfied it.
    async fn wait_read<H: Sleep + Diag>(&self, hal: &H, cmd: Cmd) -> Result<Status> {
        let to = self.cfg.timeouts.ctl;
        let what = Wait::OutputBufferFull { cmd };
        let st = self.cfg.status();
        Ok(wait::bit(hal, what, &self.regs, st, Status::OBF, true, to).await?)
    }

    // --- control path --------------------------------------------------------------

    /// `i8042_flush`: discard whatever waits in the output buffer. Returns
    /// how many bytes went; [`Fault::NoController`] after
    /// [`Retries::flush_bytes`] with `OBF` still set, [`Error::Gone`]
    /// when the status reads all ones.
    pub async fn flush<H: Sleep + Diag>(&self, hal: &H) -> Result<usize> {
        let mut count = 0;
        loop {
            let status = self.read_status();
            if status.is_all_ones() {
                return Err(Error::Gone);
            }
            if !status.is_set(Status::OBF) {
                return Ok(count);
            }
            if count >= self.cfg.retries.flush_bytes {
                return Err(Fault::NoController.into());
            }
            count += 1;
            hal.sleep(self.cfg.timeouts.flush_delay).await;
            let data = self.read_data();
            log!(
                hal,
                Debug,
                "{data:#04x} <- i8042 (flush, {})",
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
    /// without `AUXDATA` ([`Fault::AuxLoop`]).
    pub async fn command<H: Sleep + Diag>(
        &self,
        hal: &H,
        cmd: Cmd,
        param: &mut [u8],
    ) -> Result<()> {
        let need = cmd.params().max(cmd.results());
        if param.len() < need {
            return Err(Invalid::BufferTooSmall {
                need,
                have: param.len(),
            }
            .into());
        }
        if self.cfg.quirks.contains(Quirks::NOLOOP) && cmd == Cmd::AUX_LOOP {
            return Err(Fault::AuxLoop.into());
        }
        self.wait_write(hal).await?;
        log!(hal, Debug, "{cmd} -> i8042 (command)");
        self.write_command(cmd.opcode());
        for &p in &param[..cmd.params()] {
            self.wait_write(hal).await?;
            log!(hal, Debug, "{p:#04x} -> i8042 (parameter)");
            self.write_data(p);
        }
        for r in &mut param[..cmd.results()] {
            let status = self.wait_read(hal, cmd).await?;
            if cmd == Cmd::AUX_LOOP && !status.is_set(Status::AUXDATA) {
                log!(hal, Debug, "     -- i8042 (auxerr)");
                return Err(Fault::AuxLoop.into());
            }
            *r = self.read_data();
            log!(hal, Debug, "{:#04x} <- i8042 (return)", *r);
        }
        Ok(())
    }

    /// `i8042_kbd_write`: a byte to the keyboard.
    pub async fn kbd_write<H: Sleep + Diag>(&self, hal: &H, byte: u8) -> Result<()> {
        self.wait_write(hal).await?;
        log!(hal, Debug, "{byte:#04x} -> i8042 (kbd-data)");
        self.write_data(byte);
        Ok(())
    }

    /// `i8042_aux_write`: a byte to the mouse, through `AUX_SEND` on a
    /// legacy controller or `MUX_SEND + port` on a multiplexing one
    /// (`port` is ignored without a MUX).
    pub async fn aux_write<H: Sleep + Diag>(
        &mut self,
        hal: &H,
        port: Option<u8>,
        byte: u8,
    ) -> Result<()> {
        let mut p = [byte];
        let cmd = match (self.det.mux.is_some(), port) {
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
    pub async fn controller_check<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        match self.flush(hal).await {
            Ok(_) => {
                self.det.present = true;
                Ok(())
            }
            Err(e) => {
                log!(hal, Info, "No controller found");
                Err(e)
            }
        }
    }

    /// `i8042_controller_selftest`: `CTL_TEST` until it answers `0x55`,
    /// up to [`Retries::selftest`] retries 50 ms apart. A controller that
    /// never answers is an error (`-ENODEV`); one that keeps answering
    /// wrong is [`Selftest::GaveUp`] (what Linux does on x86).
    pub async fn controller_selftest<H: Sleep + Diag>(&self, hal: &H) -> Result<Selftest> {
        let mut param = [0u8];
        let mut i = 0;
        loop {
            if let Err(e) = self.command(hal, Cmd::CTL_TEST, &mut param).await {
                log!(hal, Error, "i8042 controller selftest timeout");
                return Err(e);
            }
            if param[0] == I8042_RET_CTL_TEST {
                return Ok(Selftest::Passed { attempts: i + 1 });
            }
            log!(
                hal,
                Debug,
                "i8042 controller selftest: {:#x} != {:#x}",
                param[0],
                I8042_RET_CTL_TEST
            );
            hal.sleep(self.cfg.timeouts.selftest_retry).await;
            if i >= self.cfg.retries.selftest {
                log!(
                    hal,
                    Info,
                    "giving up on controller selftest, continuing anyway..."
                );
                return Ok(Selftest::GaveUp { last: param[0] });
            }
            i += 1;
        }
    }

    /// `i8042_controller_init`: read a stable CTR (at most
    /// [`Retries::ctr_reads`] reads), disable the keyboard interface and
    /// its interrupt, handle the keylock, decide on translation, write CTR
    /// back, flush. Returns the CTR written.
    pub async fn controller_init<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Ctr> {
        let mut ctr = [0u8; 2];
        let mut n = 0u32;
        loop {
            if n >= self.cfg.retries.ctr_reads {
                log!(hal, Error, "Unable to get stable CTR read");
                return Err(Fault::UnstableCtr.into());
            }
            if n != 0 {
                hal.sleep(self.cfg.timeouts.ctr_reread_delay).await;
            }
            let slot = (n % 2) as usize;
            if let Err(e) = self
                .command(hal, Cmd::CTL_RCTR, &mut ctr[slot..=slot])
                .await
            {
                log!(hal, Error, "Can't read CTR while initializing i8042");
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
                log!(hal, Warn, "Warning: Keylock active");
            }
        }

        // "If the chip is configured into nontranslated mode by the BIOS,
        // don't bother enabling translating and be happy."
        self.det.bios_direct = !c.is_set(Ctr::XLATE);
        if self.is_direct() {
            c = c.without(Ctr::XLATE);
        }

        self.ctr = c;
        let mut p = [c.0];
        if let Err(e) = self.command(hal, Cmd::CTL_WCTR, &mut p).await {
            log!(hal, Error, "Can't write CTR while initializing i8042");
            return Err(e);
        }
        // Flush whatever accumulated while the keyboard port was disabled.
        // linux: i8042_controller_init() ignores i8042_flush()'s result.
        ignore(hal, Step::Flush, self.flush(hal).await);
        Ok(c)
    }

    /// Write the CTR shadow (`i8042_command(&i8042_ctr, I8042_CMD_CTL_WCTR)`).
    async fn write_ctr<H: Sleep + Diag>(&self, hal: &H) -> Result<()> {
        let mut p = [self.ctr.0];
        self.command(hal, Cmd::CTL_WCTR, &mut p).await
    }

    /// `i8042_toggle_aux`: enable or disable the AUX interface by command
    /// and wait for `CTR.AUXDIS` to agree (within [`Timeouts::aux_toggle`]).
    pub async fn toggle_aux<H: Sleep + Diag>(&self, hal: &H, on: bool) -> Result<()> {
        let mut param = [0u8];
        let cmd = if on {
            Cmd::AUX_ENABLE
        } else {
            Cmd::AUX_DISABLE
        };
        self.command(hal, cmd, &mut param).await?;
        // "some chips need some time to set the I8042_CTR_AUXDIS bit":
        // 100 × (udelay(50), read CTR, compare). Each look is itself an
        // awaited controller command, so the loop stays here and
        // `wait::Paced` owns the pacing, the deadline and the event.
        let mut w = wait::Paced::start(hal, Wait::AuxToggle, self.cfg.timeouts.aux_toggle);
        // Linux delays before each look; a timeout reports the last CTR.
        let mut last = None;
        loop {
            match last {
                None => w.not_yet_unread().await?,
                Some(ctr) => w.not_yet(ctr).await?,
            }
            let mut p = [0u8];
            self.command(hal, Cmd::CTL_RCTR, &mut p).await?;
            if Ctr(p[0]).is_set(Ctr::AUXDIS) != on {
                w.ready(());
                return Ok(());
            }
            last = Some(p[0]);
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
    pub async fn check_aux<H: Sleep + Diag>(&mut self, hal: &H) -> Result<AuxCheck> {
        // linux: i8042_check_aux() ignores i8042_flush()'s result.
        ignore(hal, Step::Flush, self.flush(hal).await);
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
                return Err(Fault::NoDevice { got: [p[0], 0] }.into());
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
                "Failed to disable AUX port, but continuing anyway... Is this a SiS?"
            );
            log!(
                hal,
                Warn,
                "If AUX port is really absent please use the 'i8042.noaux' option"
            );
            r.disable_failed = true;
        }
        self.toggle_aux(hal, true).await?;

        if self.cfg.quirks.contains(Quirks::KBDRESET) {
            log!(
                hal,
                Warn,
                "Attempting to reset device connected to KBD port"
            );
            // linux: i8042_check_aux() ignores i8042_kbd_write()'s result.
            ignore(hal, Step::KbdReset, self.kbd_write(hal, 0xff).await);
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
    async fn aux_irq_test<H: Sleep + Diag>(&mut self, hal: &H, r: &mut AuxCheck) -> Result<()> {
        self.enable_aux_port(hal).await?;
        let mut param = [0xa5];
        self.command(hal, Cmd::AUX_LOOP.with_results(0), &mut param)
            .await?;
        let got = wait::until(
            hal,
            Wait::AuxIrqTest,
            self.cfg.timeouts.aux_irq_test,
            || {
                let status = self.read_status();
                if !status.is_set(Status::OBF) {
                    return None;
                }
                let data = self.read_data();
                Some(status.is_set(Status::AUXDATA) && data == 0xa5)
            },
        )
        .await;
        if got == Ok(true) {
            r.irq_test = Some(true);
            return Ok(());
        }
        // "AUX IRQ was never delivered so we need to flush the
        // controller to get rid of the byte we put there"
        log!(hal, Debug, "     -- i8042 (aux irq test timeout)");
        r.irq_test = Some(false);
        // linux: i8042_check_aux() ignores i8042_flush()'s result.
        ignore(hal, Step::Flush, self.flush(hal).await);
        Err(Error::Timeout {
            waiting_for: Wait::AuxIrqTest,
            timeout: hw::Timeout::new(self.cfg.timeouts.aux_irq_test.limit),
        })
    }

    /// `i8042_set_mux_mode`: the three-byte loopback handshake that puts
    /// an active-multiplexing controller into multiplexed (`0xf0 0x56
    /// 0xa4`) or legacy (`0xf0 0xf6 0xa5`) mode. Returns the version byte
    /// the third loopback answers with. `Err` means no MUX (including the
    /// `0xac` "USB Legacy emulation interference" answer).
    pub async fn set_mux_mode<H: Sleep + Diag>(&mut self, hal: &H, multiplex: bool) -> Result<u8> {
        // linux: i8042_set_mux_mode() ignores i8042_flush()'s result.
        ignore(hal, Step::Flush, self.flush(hal).await);
        let mut p = [0xf0];
        self.command(hal, Cmd::AUX_LOOP, &mut p).await?;
        if p[0] != 0xf0 {
            return Err(Fault::NoDevice { got: [p[0], 0] }.into());
        }
        let val = if multiplex { 0x56 } else { 0xf6 };
        p = [val];
        self.command(hal, Cmd::AUX_LOOP, &mut p).await?;
        if p[0] != val {
            return Err(Fault::NoDevice { got: [p[0], 0] }.into());
        }
        let val = if multiplex { 0xa4 } else { 0xa5 };
        p = [val];
        self.command(hal, Cmd::AUX_LOOP, &mut p).await?;
        if p[0] == val || p[0] == 0xac {
            return Err(Fault::NoDevice { got: [p[0], 0] }.into());
        }
        Ok(p[0])
    }

    /// `i8042_check_mux`: detect a MUX, then disable all its ports by
    /// disabling AUX. `Ok(Some(version))` when found, `Ok(None)` when not.
    pub async fn check_mux<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Option<u8>> {
        let Ok(version) = self.set_mux_mode(hal, true).await else {
            return Ok(None);
        };
        log!(
            hal,
            Info,
            "Detected active multiplexing controller, rev {}.{}",
            (version >> 4) & 0xf,
            version & 0xf
        );
        self.ctr = self.ctr.with(Ctr::AUXDIS, 1).without(Ctr::AUXINT);
        if let Err(e) = self.write_ctr(hal).await {
            log!(hal, Error, "Failed to disable AUX port, can't use MUX");
            return Err(e);
        }
        self.det.mux = Some(version);
        Ok(Some(version))
    }

    /// `i8042_enable_kbd_port`: clear `KBDDIS`, set `KBDINT`.
    pub async fn enable_kbd_port<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        let old = self.ctr;
        self.ctr = self.ctr.without(Ctr::KBDDIS).with(Ctr::KBDINT, 1);
        if let Err(e) = self.write_ctr(hal).await {
            self.ctr = old.with(Ctr::KBDDIS, 1).without(Ctr::KBDINT);
            log!(hal, Error, "Failed to enable KBD port");
            return Err(e);
        }
        Ok(())
    }

    /// `i8042_enable_aux_port`: clear `AUXDIS`, set `AUXINT`.
    pub async fn enable_aux_port<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        let old = self.ctr;
        self.ctr = self.ctr.without(Ctr::AUXDIS).with(Ctr::AUXINT, 1);
        if let Err(e) = self.write_ctr(hal).await {
            self.ctr = old.with(Ctr::AUXDIS, 1).without(Ctr::AUXINT);
            log!(hal, Error, "Failed to enable AUX port");
            return Err(e);
        }
        Ok(())
    }

    /// `i8042_enable_mux_ports`: `MUX_PFX + n`, `AUX_ENABLE` for each of
    /// the four ports, then the AUX port.
    pub async fn enable_mux_ports<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        let mut param = [0u8];
        for i in 0..I8042_NUM_MUX_PORTS {
            // linux: i8042_enable_mux_ports() ignores both commands' results.
            let r = self.command(hal, Cmd::MUX_PFX.mux(i), &mut param).await;
            ignore(hal, Step::MuxPortEnable, r);
            let r = self.command(hal, Cmd::AUX_ENABLE, &mut param).await;
            ignore(hal, Step::MuxPortEnable, r);
        }
        self.enable_aux_port(hal).await
    }

    /// `i8042_port_close` for the keyboard: set `KBDDIS`, clear `KBDINT`.
    pub async fn disable_kbd_port<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.ctr = self.ctr.with(Ctr::KBDDIS, 1).without(Ctr::KBDINT);
        self.write_ctr(hal).await
    }

    /// `i8042_port_close` for AUX: set `AUXDIS`, clear `AUXINT`.
    pub async fn disable_aux_port<H: Sleep + Diag>(&mut self, hal: &H) -> Result<()> {
        self.ctr = self.ctr.with(Ctr::AUXDIS, 1).without(Ctr::AUXINT);
        self.write_ctr(hal).await
    }

    /// `i8042_controller_reset`: flush, disable both interfaces, leave MUX
    /// mode, self-test if the reset mode wants it, restore the BIOS's CTR.
    pub async fn controller_reset<H: Sleep + Diag>(&mut self, hal: &H, s2r_wants_reset: bool) {
        // linux: i8042_controller_reset() ignores i8042_flush()'s result.
        ignore(hal, Step::Flush, self.flush(hal).await);
        self.ctr = self
            .ctr
            .with(Ctr::KBDDIS, 1)
            .with(Ctr::AUXDIS, 1)
            .without(Ctr::KBDINT)
            .without(Ctr::AUXINT);
        if self.write_ctr(hal).await.is_err() {
            log!(hal, Warn, "Can't write CTR while resetting");
        }
        if self.det.mux.is_some() {
            // linux: i8042_controller_reset() ignores i8042_set_mux_mode()'s result.
            let r = self.set_mux_mode(hal, false).await;
            ignore(hal, Step::MuxLegacy, r);
        }
        if self.cfg.reset_mode().wants_selftest(s2r_wants_reset) {
            // linux: i8042_controller_reset() ignores the self test's result.
            ignore(hal, Step::Selftest, self.controller_selftest(hal).await);
        }
        let mut p = [self.initial_ctr.0];
        if self.command(hal, Cmd::CTL_WCTR, &mut p).await.is_err() {
            log!(hal, Warn, "Can't restore CTR");
        }
    }

    /// `i8042_init` + `i8042_probe`: check, (self-test under
    /// `RESET_ALWAYS`), init, set up AUX (`i8042_setup_aux`: check, MUX
    /// unless `NOMUX`, enable) unless `NOAUX`, set up the keyboard
    /// (`i8042_setup_kbd`) unless `NOKBD`. An absent AUX port is not an
    /// error (`-ENODEV` is tolerated); a keyboard enable failure resets
    /// the controller and fails.
    pub async fn probe<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Probe> {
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
                Err(e) if is_controller_failure(&e) => {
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
    async fn setup_aux<H: Sleep + Diag>(&mut self, hal: &H) -> Result<Option<u8>> {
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

impl<M: Mmio, H: Sleep + Diag> Ps2Port<H> for KbdPort<'_, M> {
    fn write(&mut self, hal: &H, byte: u8) -> impl Future<Output = Result<()>> {
        self.ctrl.kbd_write(hal, byte)
    }
    fn read(&mut self) -> Result<Option<RxByte>> {
        let Some(b) = self.ctrl.try_poll()? else {
            return Ok(None);
        };
        Ok((b.port == Port::Kbd).then(|| b.rx()))
    }
}

/// The AUX interface as a [`Ps2Port`]: `write` is `i8042_aux_write`,
/// `read` is `poll` keeping this port's bytes.
#[derive(Debug)]
pub struct AuxPort<'a, M: Mmio> {
    ctrl: &'a mut Controller<M>,
    mux: Option<u8>,
}

impl<M: Mmio, H: Sleep + Diag> Ps2Port<H> for AuxPort<'_, M> {
    fn write(&mut self, hal: &H, byte: u8) -> impl Future<Output = Result<()>> {
        self.ctrl.aux_write(hal, self.mux, byte)
    }
    fn read(&mut self) -> Result<Option<RxByte>> {
        let Some(b) = self.ctrl.try_poll()? else {
            return Ok(None);
        };
        let mine = match (b.port, self.mux, self.ctrl.mux_present()) {
            (Port::Aux, _, false) | (Port::Mux(_), None, true) => true,
            (Port::Mux(p), Some(m), true) => p == m,
            _ => false,
        };
        Ok(mine.then(|| b.rx()))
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
        assert_eq!(Timeouts::LINUX.ctl.limit, ms(500));
        assert_eq!(Config::LINUX.reset_mode(), ResetMode::OnS2ram);
        assert_eq!(
            port_disabled(Quirks::NOKBD, Port::Kbd),
            Some(Unsupported::PortDisabled)
        );
        assert_eq!(port_disabled(Quirks::NOKBD, Port::Aux), None);
    }
}

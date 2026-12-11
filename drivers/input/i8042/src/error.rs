//! Everything that can go wrong, as data.
//!
//! Linux's i8042 and PS/2 layers return `-1`/`-EIO`/`-ENODEV`/`-EPROTO`
//! and log; here each distinct cause is a variant so the caller sees what
//! happened and what Linux would do next (continue without AUX, give up
//! on the self test, retry the device). A status register that reads all
//! ones (nothing decodes the controller's addresses; an ISA bus returns
//! `0xff`) is `Error::Gone`.

use crate::wire::Cmd;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `I8042_STR_IBF` to clear before a write (`i8042_wait_write`).
        InputBufferEmpty => "IBF to clear",
        /// `I8042_STR_OBF` to set for a result byte (`i8042_wait_read`).
        OutputBufferFull { cmd: Cmd } => "OBF after command {cmd}",
        /// `I8042_CTR_AUXDIS` to follow an AUX enable/disable (`i8042_toggle_aux`).
        AuxToggle => "CTR.AUXDIS to follow the AUX enable/disable",
        /// The loopback byte of the AUX IRQ test (`i8042_check_aux`, 250 ms).
        AuxIrqTest => "the AUX loopback byte to arrive",
        /// A device's ACK to a byte (`ps2_do_sendbyte`).
        Ack { byte: u8 } => "an ACK for {byte:#04x}",
        /// A device's response bytes (`__ps2_command`).
        Response { cmd: Cmd } => "the response to {cmd}",
        /// Stray bytes to discard (`ps2_drain`).
        Drain => "bytes to drain",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// More parameter or result bytes than the buffer holds.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A MUX port number at or above `I8042_NUM_MUX_PORTS`.
        MuxPort(u8) => "MUX port {} out of range",
        /// A command whose result count exceeds the PS/2 command buffer
        /// (`__ps2_command`: `WARN_ON(receive > sizeof(cmdbuf))`).
        TooManyResults(usize) => "{} result bytes exceed the command buffer",
    }
    /// What this driver does not do.
    pub enum Unsupported {
        /// The port was disabled by configuration (`i8042.nokbd` / `i8042.noaux`).
        PortDisabled => "port disabled by configuration",
        /// NCD terminal keyboards need a non-translating controller
        /// (`atkbd_probe`: "NCD terminal keyboards are only supported ...").
        NcdTranslated => "NCD terminal keyboard on a translating controller",
    }
    /// What the controller or a device reported.
    pub enum Fault {
        /// `i8042_flush` drained `I8042_BUFFER_SIZE` bytes and `OBF` was
        /// still set (`i8042_controller_check`: "No controller found", `-ENODEV`).
        NoController => "no controller found (flush never emptied the buffer)",
        /// `I8042_CMD_AUX_LOOP` was refused: the `NOLOOP` quirk is set
        /// (`__i8042_command` returns `-1`), or the byte came back without
        /// `I8042_STR_AUXDATA` ("auxerr").
        AuxLoop => "AUX loopback refused or answered on the wrong interface",
        /// A device sent `0xfe` (NAK) to every attempt (`ps2_do_sendbyte`,
        /// `-EAGAIN`, reported by `__ps2_command` as `-EPROTO`).
        Nak => "device NAKed every attempt",
        /// A device answered a resend with `0xfc` (`PS2_RET_ERR`, `-EPROTO`).
        DeviceError => "device reported an error (0xfc)",
        /// The response was shorter than the command's result count
        /// (`__ps2_command`, `-EPROTO`).
        ShortResponse { missing: u8 } => "response {missing} byte(s) short",
        /// A device is not what the probe expected: the keyboard id is not
        /// a keyboard id, the mouse id is not a mouse id, the BAT did not
        /// pass (`atkbd_probe` / `psmouse_probe` / `psmouse_reset`,
        /// `-ENODEV`/`-EIO`).
        NoDevice { got: [u8; 2] } => "no such device (got {got:02x?})",
        /// The controller's command byte could not be read twice alike
        /// (`i8042_controller_init`: "Unable to get stable CTR read", `-EIO`).
        UnstableCtr => "unable to get a stable CTR read",
    }
}

/// Is `e` a timeout or a vanished controller (Linux's `-1` from
/// `i8042_command`), as opposed to a device's answer?
#[inline]
#[must_use]
pub const fn is_controller_failure(e: &Error) -> bool {
    matches!(e.kind(), hw::Kind::Timeout | hw::Kind::Gone)
}

/// What a deliberately discarded result was for (`hw::ignore` labels):
/// each is a place where Linux ignores a return value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// `i8042_flush()` before a probe step.
    Flush,
    /// `i8042_kbd_write(0xff)` under `i8042.kbdreset`.
    KbdReset,
    /// `MUX_PFX + n`, `AUX_ENABLE` in `i8042_enable_mux_ports()`.
    MuxPortEnable,
    /// `i8042_set_mux_mode(false)` in `i8042_controller_reset()`.
    MuxLegacy,
    /// `i8042_controller_selftest()` in `i8042_controller_reset()`.
    Selftest,
    /// A command of a mouse detection sequence (`intellimouse_detect`).
    MouseDetect,
    /// A `psmouse_initialize()` setting.
    MouseInitialize,
    /// `atkbd_select_set()`'s `SSCANSET` / `SETALL_MBR`.
    SelectSet,
}

impl hw::Label for Step {
    const DEVICE: &'static str = crate::DEVICE;
    fn name(&self) -> &'static str {
        match self {
            Self::Flush => "Flush",
            Self::KbdReset => "KbdReset",
            Self::MuxPortEnable => "MuxPortEnable",
            Self::MuxLegacy => "MuxLegacy",
            Self::Selftest => "Selftest",
            Self::MouseDetect => "MouseDetect",
            Self::MouseInitialize => "MouseInitialize",
            Self::SelectSet => "SelectSet",
        }
    }
}

/// [`hw::ignore`] for a step Linux discards the result of, except that a
/// vanished controller still ends the sequence: Linux never sees one (its
/// `i8042_command` times out), and every later decision would be made on
/// bytes that cannot come (a "no device" from an all-ones id).
#[inline]
pub(crate) fn ignore_unless_gone<H: hw::Diag + ?Sized, T>(
    hal: &H,
    what: Step,
    result: Result<T>,
) -> Result<()> {
    if let Err(Error::Gone) = result {
        return Err(Error::Gone);
    }
    hw::ignore(hal, what, result);
    Ok(())
}

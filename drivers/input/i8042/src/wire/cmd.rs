//! The command word.
//!
//! Linux encodes an i8042 controller command and a PS/2 device command the
//! same way (`include/linux/i8042.h`, `drivers/input/serio/libps2.c`,
//! `atkbd.c`, `psmouse.h`): the low byte is the opcode put on the wire,
//! bits 8..12 the number of result bytes to read back, bits 12..16 the
//! number of parameter bytes to send after the opcode. `__i8042_command`
//! and `__ps2_command` both decode `(command >> 12) & 0xf` and
//! `(command >> 8) & 0xf`; so does [`Cmd`].

/// A command word: opcode plus parameter and result counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct Cmd(pub u16);

impl core::fmt::Display for Cmd {
    /// The opcode as it goes on the wire (`0xd4`).
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:#04x}", self.opcode())
    }
}
impl Cmd {
    /// A command with `opcode`, sending `params` bytes and expecting
    /// `results` bytes back. Counts above 15 do not fit and are masked
    /// (Linux has none above 3).
    #[inline(always)]
    #[must_use]
    pub const fn new(opcode: u8, params: u8, results: u8) -> Self {
        Self(opcode as u16 | ((results as u16 & 0xf) << 8) | ((params as u16 & 0xf) << 12))
    }
    /// The byte written to the controller or device.
    #[inline(always)]
    #[must_use]
    pub const fn opcode(self) -> u8 {
        self.0 as u8
    }
    /// Parameter bytes that follow the opcode (`(command >> 12) & 0xf`).
    #[inline(always)]
    #[must_use]
    pub const fn params(self) -> usize {
        ((self.0 >> 12) & 0xf) as usize
    }
    /// Result bytes read back (`(command >> 8) & 0xf`).
    #[inline(always)]
    #[must_use]
    pub const fn results(self) -> usize {
        ((self.0 >> 8) & 0xf) as usize
    }
    /// The same opcode and parameters with `n` result bytes (what
    /// `I8042_CMD_AUX_LOOP & 0xf0ff` and `PSMOUSE_CMD_POLL | (pktsize << 8)`
    /// do).
    #[inline(always)]
    #[must_use]
    pub const fn with_results(self, n: u8) -> Self {
        Self((self.0 & 0xf0ff) | ((n as u16 & 0xf) << 8))
    }
    /// The MUX-prefixed form of an AUX command: `I8042_CMD_MUX_PFX + port`
    /// (`i8042_enable_mux_ports`) and `I8042_CMD_MUX_SEND + port`
    /// (`i8042_aux_write`).
    #[inline(always)]
    #[must_use]
    pub const fn mux(self, port: u8) -> Self {
        Self(self.0 + (port & 3) as u16)
    }

    // --- i8042 controller commands (`I8042_CMD_*`) -------------------------

    /// Read the command byte.
    pub const CTL_RCTR: Cmd = Cmd(0x0120);
    /// Write the command byte.
    pub const CTL_WCTR: Cmd = Cmd(0x1060);
    /// Controller self test; answers [`I8042_RET_CTL_TEST`](crate::regs::I8042_RET_CTL_TEST).
    pub const CTL_TEST: Cmd = Cmd(0x01aa);
    /// Disable the keyboard interface.
    pub const KBD_DISABLE: Cmd = Cmd(0x00ad);
    /// Enable the keyboard interface.
    pub const KBD_ENABLE: Cmd = Cmd(0x00ae);
    /// Keyboard interface test.
    pub const KBD_TEST: Cmd = Cmd(0x01ab);
    /// Keyboard loopback: the parameter comes back on the keyboard interface.
    pub const KBD_LOOP: Cmd = Cmd(0x11d2);
    /// Disable the AUX interface.
    pub const AUX_DISABLE: Cmd = Cmd(0x00a7);
    /// Enable the AUX interface.
    pub const AUX_ENABLE: Cmd = Cmd(0x00a8);
    /// AUX interface test (0 ok, 1..=3 line stuck, 0xff general error).
    pub const AUX_TEST: Cmd = Cmd(0x01a9);
    /// Send the parameter to the mouse.
    pub const AUX_SEND: Cmd = Cmd(0x10d4);
    /// AUX loopback: the parameter comes back on the AUX interface.
    pub const AUX_LOOP: Cmd = Cmd(0x11d3);
    /// Active multiplexing: prefix selecting a MUX port for the next command.
    pub const MUX_PFX: Cmd = Cmd(0x0090);
    /// Active multiplexing: send the parameter to MUX port `n` (`+ n`).
    pub const MUX_SEND: Cmd = Cmd(0x1090);

    // --- PS/2 device commands shared by keyboards and mice (`PS2_CMD_*`) ---

    /// Set 1:1 scaling (mouse).
    pub const PS2_SETSCALE11: Cmd = Cmd(0x00e6);
    /// Set resolution (mouse).
    pub const PS2_SETRES: Cmd = Cmd(0x10e8);
    /// Set extra LEDs (keyboards with `ATKBD_CMD_EX_ENABLE`).
    pub const PS2_EX_SETLEDS: Cmd = Cmd(0x20eb);
    /// Set LEDs.
    pub const PS2_SETLEDS: Cmd = Cmd(0x10ed);
    /// Get device id.
    pub const PS2_GETID: Cmd = Cmd(0x02f2);
    /// Set repeat rate (keyboard) / report rate (mouse).
    pub const PS2_SETREP: Cmd = Cmd(0x10f3);
    /// Reset and run the BAT: answers `0xaa` then (mice) `0x00`.
    pub const PS2_RESET_BAT: Cmd = Cmd(0x02ff);

    // --- AT keyboard commands (`ATKBD_CMD_*`) ----------------------------------

    /// Set LEDs.
    pub const ATKBD_SETLEDS: Cmd = Cmd(0x10ed);
    /// Get the current scancode set (parameter 0).
    pub const ATKBD_GSCANSET: Cmd = Cmd(0x11f0);
    /// Select a scancode set.
    pub const ATKBD_SSCANSET: Cmd = Cmd(0x10f0);
    /// Get id.
    pub const ATKBD_GETID: Cmd = Cmd(0x02f2);
    /// Set typematic rate and delay.
    pub const ATKBD_SETREP: Cmd = Cmd(0x10f3);
    /// Enable scanning.
    pub const ATKBD_ENABLE: Cmd = Cmd(0x00f4);
    /// Reset to defaults and disable.
    pub const ATKBD_RESET_DIS: Cmd = Cmd(0x00f5);
    /// Reset to defaults.
    pub const ATKBD_RESET_DEF: Cmd = Cmd(0x00f6);
    /// Set all keys to make/break (set 3).
    pub const ATKBD_SETALL_MB: Cmd = Cmd(0x00f8);
    /// Set all keys to make/break/repeat (set 3).
    pub const ATKBD_SETALL_MBR: Cmd = Cmd(0x00fa);
    /// Reset and BAT.
    pub const ATKBD_RESET_BAT: Cmd = Cmd(0x02ff);
    /// Resend the last byte.
    pub const ATKBD_RESEND: Cmd = Cmd(0x00fe);
    /// Enable the extra keys of IBM RapidAccess / EzKey keyboards.
    pub const ATKBD_EX_ENABLE: Cmd = Cmd(0x10ea);
    /// Set the extra LEDs of those keyboards.
    pub const ATKBD_EX_SETLEDS: Cmd = Cmd(0x20eb);
    /// OmniKey get id.
    pub const ATKBD_OK_GETID: Cmd = Cmd(0x02e8);

    // --- PS/2 mouse commands (`PSMOUSE_CMD_*`) -----------------------------------

    /// Set 1:1 scaling.
    pub const PSMOUSE_SETSCALE11: Cmd = Cmd(0x00e6);
    /// Set 2:1 scaling.
    pub const PSMOUSE_SETSCALE21: Cmd = Cmd(0x00e7);
    /// Set resolution.
    pub const PSMOUSE_SETRES: Cmd = Cmd(0x10e8);
    /// Status request: three bytes back.
    pub const PSMOUSE_GETINFO: Cmd = Cmd(0x03e9);
    /// Stream mode.
    pub const PSMOUSE_SETSTREAM: Cmd = Cmd(0x00ea);
    /// Remote (polled) mode.
    pub const PSMOUSE_SETPOLL: Cmd = Cmd(0x00f0);
    /// Read data: the caller sets the result count to the packet size.
    pub const PSMOUSE_POLL: Cmd = Cmd(0x00eb);
    /// Reset wrap mode.
    pub const PSMOUSE_RESET_WRAP: Cmd = Cmd(0x00ec);
    /// Get id.
    pub const PSMOUSE_GETID: Cmd = Cmd(0x02f2);
    /// Set report rate.
    pub const PSMOUSE_SETRATE: Cmd = Cmd(0x10f3);
    /// Enable reporting.
    pub const PSMOUSE_ENABLE: Cmd = Cmd(0x00f4);
    /// Disable reporting.
    pub const PSMOUSE_DISABLE: Cmd = Cmd(0x00f5);
    /// Set defaults and disable.
    pub const PSMOUSE_RESET_DIS: Cmd = Cmd(0x00f6);
    /// Reset and BAT.
    pub const PSMOUSE_RESET_BAT: Cmd = Cmd(0x02ff);
}

/// Bytes a PS/2 device sends in reply to commands (`PS2_RET_*`,
/// `ATKBD_RET_*`, `PSMOUSE_RET_*`).
pub mod ret {
    /// Basic assurance test passed.
    pub const BAT: u8 = 0xaa;
    /// Mouse id byte after BAT.
    pub const ID: u8 = 0x00;
    /// Acknowledge.
    pub const ACK: u8 = 0xfa;
    /// Negative acknowledge: resend.
    pub const NAK: u8 = 0xfe;
    /// Error after a resend (`PS2_RET_ERR`).
    pub const ERR: u8 = 0xfc;
    /// Keyboard: too many keys / BAT failure (`ATKBD_RET_ERR`).
    pub const KBD_ERR: u8 = 0xff;
    /// Keyboard: `0xe0` prefix.
    pub const EMUL0: u8 = 0xe0;
    /// Keyboard: `0xe1` prefix.
    pub const EMUL1: u8 = 0xe1;
    /// Keyboard: release prefix (set 2/3).
    pub const RELEASE: u8 = 0xf0;
    /// Keyboard: Hanja key (sends no break code).
    pub const HANJA: u8 = 0xf1;
    /// Keyboard: Hangeul key (sends no break code).
    pub const HANGEUL: u8 = 0xf2;
}

/// `ps2_is_keyboard_id`: the first id byte of a keyboard.
#[inline]
#[must_use]
pub const fn is_keyboard_id(id: u8) -> bool {
    matches!(
        id,
        0xab | // regular keyboards
        0xac | // NCD Sun keyboard
        0x2b | // Trust keyboard, translated
        0x5d | // Trust keyboard
        0x60 | // NMB SGI keyboard, translated
        0x47 // NMB SGI keyboard
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants_decode() {
        assert_eq!(Cmd::CTL_RCTR.opcode(), 0x20);
        assert_eq!((Cmd::CTL_RCTR.params(), Cmd::CTL_RCTR.results()), (0, 1));
        assert_eq!((Cmd::CTL_WCTR.params(), Cmd::CTL_WCTR.results()), (1, 0));
        assert_eq!((Cmd::AUX_LOOP.params(), Cmd::AUX_LOOP.results()), (1, 1));
        assert_eq!(Cmd::AUX_LOOP.with_results(0), Cmd(0x10d3));
        assert_eq!(Cmd::MUX_SEND.mux(3), Cmd(0x1093));
        assert_eq!(Cmd::MUX_PFX.mux(2).opcode(), 0x92);
        assert_eq!(Cmd::PSMOUSE_POLL.with_results(4), Cmd(0x04eb));
        assert_eq!(Cmd::PS2_RESET_BAT.results(), 2);
        assert_eq!(Cmd::ATKBD_EX_SETLEDS.params(), 2);
        assert!(is_keyboard_id(0xab) && is_keyboard_id(0x5d) && !is_keyboard_id(0x00));
    }

    proptest! {
        #[test]
        fn new_roundtrips(opcode: u8, params in 0u8..16, results in 0u8..16) {
            let c = Cmd::new(opcode, params, results);
            prop_assert_eq!(c.opcode(), opcode);
            prop_assert_eq!(c.params(), usize::from(params));
            prop_assert_eq!(c.results(), usize::from(results));
            prop_assert_eq!(c.with_results(results), c);
        }
    }
}

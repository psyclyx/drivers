//! The i8042's registers and their bits, with Linux's names
//! (`include/linux/i8042.h`, `drivers/input/serio/i8042-acpipnpio.h`).
//!
//! The controller has one byte-wide data register and one byte-wide
//! register that reads as status and writes as command. On a PC they are
//! I/O ports `0x60` and `0x64`; on other buses they sit in a memory window
//! at some stride. The driver addresses them as byte offsets into an
//! [`Mmio`](hw::Mmio) region ([`DATA_OFF`] and [`CMD_OFF`] by default,
//! overridable in [`Config`](crate::ctrl::Config)), so a
//! `hw::PortWindow` at base `0x60` and a memory-mapped block both
//! work.

use hw::bitfield;

/// I/O port of the data register on a PC (`I8042_DATA_REG`).
pub const I8042_DATA_REG: u16 = 0x60;
/// I/O port of the command/status register on a PC (`I8042_COMMAND_REG`,
/// `I8042_STATUS_REG`).
pub const I8042_COMMAND_REG: u16 = 0x64;
/// Default byte offset of the data register inside the driver's region.
pub const DATA_OFF: usize = 0;
/// Default byte offset of the command/status register inside the region
/// (`0x64 - 0x60`).
pub const CMD_OFF: usize = 4;

/// What the controller answers to `I8042_CMD_CTL_TEST` when healthy
/// (`I8042_RET_CTL_TEST`).
pub const I8042_RET_CTL_TEST: u8 = 0x55;
/// Expected maximum internal buffer size, the bound on a flush
/// (`I8042_BUFFER_SIZE`).
pub const I8042_BUFFER_SIZE: usize = 16;
/// Number of AUX ports an active-multiplexing controller has
/// (`I8042_NUM_MUX_PORTS`).
pub const I8042_NUM_MUX_PORTS: u8 = 4;
/// `I8042_CTL_TIMEOUT`: how many `udelay(50)` steps `i8042_wait_read` /
/// `i8042_wait_write` take before giving up.
pub const I8042_CTL_TIMEOUT: u32 = 10000;

hw::regs! {
    /// The two registers at their PC layout ([`DATA_OFF`], [`CMD_OFF`]
    /// from port `0x60`). A caller that moves them
    /// (`Config::data_off`/`cmd_off`) moves these offsets with them.
    pub map I8042 {
        /// The data register (`i8042_read_data` / `i8042_write_data`).
        I8042_DATA: u8 = DATA_OFF;
        /// The status register (read side of `I8042_STATUS_REG`).
        I8042_STATUS: Status = CMD_OFF;
        /// The command register (write side, `I8042_COMMAND_REG`).
        I8042_COMMAND: u8 = CMD_OFF;
    }
}

bitfield! {
    /// The status register (`I8042_STR_*`).
    pub struct Status(u8) {
        /// Output buffer full: a byte waits in the data register.
        OBF: [0],
        /// Input buffer full: the controller has not consumed the last write.
        IBF: [1],
        /// System flag (set by the self test); on an active-multiplexing
        /// controller this bit is `I8042_STR_MUXERR` instead.
        MUXERR: [2],
        /// Last write went to the command register (1) or the data register (0).
        CMDDAT: [3],
        /// Keyboard lock is *inactive* when set (`I8042_STR_KEYLOCK`).
        KEYLOCK: [4],
        /// The waiting byte came from the AUX (mouse) interface.
        AUXDATA: [5],
        /// Timeout error (`I8042_STR_TIMEOUT`).
        TIMEOUT: [6],
        /// Parity error (`I8042_STR_PARITY`).
        PARITY: [7],
    }
}

impl Status {
    /// The MUX port the byte came from: `(str >> 6) & 3`
    /// (`i8042_handle_mux`), which reuses the TIMEOUT/PARITY bits.
    #[inline(always)]
    #[must_use]
    pub const fn mux_port(self) -> u8 {
        (self.0 >> 6) & 3
    }
}

bitfield! {
    /// The command byte (`I8042_CTR_*`), read with `I8042_CMD_CTL_RCTR`
    /// and written with `I8042_CMD_CTL_WCTR`.
    pub struct Ctr(u8) {
        /// Keyboard interrupt (IRQ1) enable.
        KBDINT: [0],
        /// AUX interrupt (IRQ12) enable.
        AUXINT: [1],
        /// System flag.
        SYSFLAG: [2],
        /// Ignore the keyboard lock (`I8042_CTR_IGNKEYLOCK`).
        IGNKEYLOCK: [3],
        /// Keyboard interface disabled.
        KBDDIS: [4],
        /// AUX interface disabled.
        AUXDIS: [5],
        /// Translate scancode set 2 to set 1 on the keyboard interface.
        XLATE: [6],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_match_linux() {
        assert_eq!(Status::OBF.mask(), 0x01);
        assert_eq!(Status::IBF.mask(), 0x02);
        assert_eq!(Status::MUXERR.mask(), 0x04);
        assert_eq!(Status::CMDDAT.mask(), 0x08);
        assert_eq!(Status::KEYLOCK.mask(), 0x10);
        assert_eq!(Status::AUXDATA.mask(), 0x20);
        assert_eq!(Status::TIMEOUT.mask(), 0x40);
        assert_eq!(Status::PARITY.mask(), 0x80);
        assert_eq!(Ctr::KBDINT.mask(), 0x01);
        assert_eq!(Ctr::AUXINT.mask(), 0x02);
        assert_eq!(Ctr::IGNKEYLOCK.mask(), 0x08);
        assert_eq!(Ctr::KBDDIS.mask(), 0x10);
        assert_eq!(Ctr::AUXDIS.mask(), 0x20);
        assert_eq!(Ctr::XLATE.mask(), 0x40);
        assert_eq!(Status(0xc1).mux_port(), 3);
        assert_eq!(Status(0x41).mux_port(), 1);
    }
}

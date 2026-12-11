//! Protocols, hardware capabilities and the read/program command
//! descriptions of `include/linux/mtd/spi-nor.h` and
//! `drivers/mtd/spi-nor/core.h`, with the selection rules of
//! `spi_nor_select_read()` / `spi_nor_select_pp()`.

use hw::flags;

/// An SPI protocol `x-y-z`: the bus widths of the opcode, address and data
/// phases, and whether they are double transfer rate (`enum
/// spi_nor_protocol`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Proto {
    /// Opcode phase width (1, 2, 4 or 8).
    pub cmd: u8,
    /// Address phase width.
    pub addr: u8,
    /// Data phase width.
    pub data: u8,
    /// Double transfer rate.
    pub dtr: bool,
}

impl Proto {
    const fn str(cmd: u8, addr: u8, data: u8) -> Self {
        Self {
            cmd,
            addr,
            data,
            dtr: false,
        }
    }
    const fn dtr(cmd: u8, addr: u8, data: u8) -> Self {
        Self {
            cmd,
            addr,
            data,
            dtr: true,
        }
    }
    /// `SNOR_PROTO_1_1_1`.
    pub const P1_1_1: Self = Self::str(1, 1, 1);
    /// `SNOR_PROTO_1_1_2`.
    pub const P1_1_2: Self = Self::str(1, 1, 2);
    /// `SNOR_PROTO_1_2_2`.
    pub const P1_2_2: Self = Self::str(1, 2, 2);
    /// `SNOR_PROTO_2_2_2`.
    pub const P2_2_2: Self = Self::str(2, 2, 2);
    /// `SNOR_PROTO_1_1_4`.
    pub const P1_1_4: Self = Self::str(1, 1, 4);
    /// `SNOR_PROTO_1_4_4`.
    pub const P1_4_4: Self = Self::str(1, 4, 4);
    /// `SNOR_PROTO_4_4_4`.
    pub const P4_4_4: Self = Self::str(4, 4, 4);
    /// `SNOR_PROTO_1_1_8`.
    pub const P1_1_8: Self = Self::str(1, 1, 8);
    /// `SNOR_PROTO_1_8_8`.
    pub const P1_8_8: Self = Self::str(1, 8, 8);
    /// `SNOR_PROTO_8_8_8`.
    pub const P8_8_8: Self = Self::str(8, 8, 8);
    /// `SNOR_PROTO_1_1_1_DTR`.
    pub const P1_1_1_DTR: Self = Self::dtr(1, 1, 1);
    /// `SNOR_PROTO_1_2_2_DTR`.
    pub const P1_2_2_DTR: Self = Self::dtr(1, 2, 2);
    /// `SNOR_PROTO_1_4_4_DTR`.
    pub const P1_4_4_DTR: Self = Self::dtr(1, 4, 4);
    /// `SNOR_PROTO_1_8_8_DTR`.
    pub const P1_8_8_DTR: Self = Self::dtr(1, 8, 8);
    /// `SNOR_PROTO_8_8_8_DTR`.
    pub const P8_8_8_DTR: Self = Self::dtr(8, 8, 8);
}

flags! {
    /// `SNOR_HWCAPS_*`: what a flash (or a controller) can do, bit-compatible
    /// with Linux. Bits 0..16 are reads (`SNOR_HWCAPS_READ_MASK`), 16..24
    /// page programs (`SNOR_HWCAPS_PP_MASK`); within each group a higher
    /// bit is a faster command.
    pub struct Hwcaps(u32) {
        /// `SNOR_HWCAPS_READ` (0x03).
        READ = 0, "SNOR_HWCAPS_READ";
        /// `SNOR_HWCAPS_READ_FAST` (0x0b).
        READ_FAST = 1, "SNOR_HWCAPS_READ_FAST";
        /// `SNOR_HWCAPS_READ_1_1_1_DTR`.
        READ_1_1_1_DTR = 2, "SNOR_HWCAPS_READ_1_1_1_DTR";
        /// `SNOR_HWCAPS_READ_1_1_2`.
        READ_1_1_2 = 3, "SNOR_HWCAPS_READ_1_1_2";
        /// `SNOR_HWCAPS_READ_1_2_2`.
        READ_1_2_2 = 4, "SNOR_HWCAPS_READ_1_2_2";
        /// `SNOR_HWCAPS_READ_2_2_2`.
        READ_2_2_2 = 5, "SNOR_HWCAPS_READ_2_2_2";
        /// `SNOR_HWCAPS_READ_1_2_2_DTR`.
        READ_1_2_2_DTR = 6, "SNOR_HWCAPS_READ_1_2_2_DTR";
        /// `SNOR_HWCAPS_READ_1_1_4`.
        READ_1_1_4 = 7, "SNOR_HWCAPS_READ_1_1_4";
        /// `SNOR_HWCAPS_READ_1_4_4`.
        READ_1_4_4 = 8, "SNOR_HWCAPS_READ_1_4_4";
        /// `SNOR_HWCAPS_READ_4_4_4`.
        READ_4_4_4 = 9, "SNOR_HWCAPS_READ_4_4_4";
        /// `SNOR_HWCAPS_READ_1_4_4_DTR`.
        READ_1_4_4_DTR = 10, "SNOR_HWCAPS_READ_1_4_4_DTR";
        /// `SNOR_HWCAPS_READ_1_1_8`.
        READ_1_1_8 = 11, "SNOR_HWCAPS_READ_1_1_8";
        /// `SNOR_HWCAPS_READ_1_8_8`.
        READ_1_8_8 = 12, "SNOR_HWCAPS_READ_1_8_8";
        /// `SNOR_HWCAPS_READ_8_8_8`.
        READ_8_8_8 = 13, "SNOR_HWCAPS_READ_8_8_8";
        /// `SNOR_HWCAPS_READ_1_8_8_DTR`.
        READ_1_8_8_DTR = 14, "SNOR_HWCAPS_READ_1_8_8_DTR";
        /// `SNOR_HWCAPS_READ_8_8_8_DTR`.
        READ_8_8_8_DTR = 15, "SNOR_HWCAPS_READ_8_8_8_DTR";
        /// `SNOR_HWCAPS_PP` (0x02).
        PP = 16, "SNOR_HWCAPS_PP";
        /// `SNOR_HWCAPS_PP_1_1_4`.
        PP_1_1_4 = 17, "SNOR_HWCAPS_PP_1_1_4";
        /// `SNOR_HWCAPS_PP_1_4_4`.
        PP_1_4_4 = 18, "SNOR_HWCAPS_PP_1_4_4";
        /// `SNOR_HWCAPS_PP_4_4_4`.
        PP_4_4_4 = 19, "SNOR_HWCAPS_PP_4_4_4";
        /// `SNOR_HWCAPS_PP_1_1_8`.
        PP_1_1_8 = 20, "SNOR_HWCAPS_PP_1_1_8";
        /// `SNOR_HWCAPS_PP_1_8_8`.
        PP_1_8_8 = 21, "SNOR_HWCAPS_PP_1_8_8";
        /// `SNOR_HWCAPS_PP_8_8_8`.
        PP_8_8_8 = 22, "SNOR_HWCAPS_PP_8_8_8";
        /// `SNOR_HWCAPS_PP_8_8_8_DTR`.
        PP_8_8_8_DTR = 23, "SNOR_HWCAPS_PP_8_8_8_DTR";
    }
}

/// `SNOR_HWCAPS_READ_MASK`.
pub const HWCAPS_READ_MASK: u32 = 0xffff;
/// `SNOR_HWCAPS_PP_MASK`.
pub const HWCAPS_PP_MASK: u32 = 0x00ff_0000;
/// Number of read capability bits (one [`ReadCmd`] slot each).
pub const READ_MAX: usize = 16;
/// Number of page program capability bits (one [`PpCmd`] slot each).
pub const PP_MAX: usize = 8;

/// The protocol of each read capability bit (the `SNOR_CMD_READ_*` slots).
pub const READ_PROTOS: [Proto; READ_MAX] = [
    Proto::P1_1_1,
    Proto::P1_1_1,
    Proto::P1_1_1_DTR,
    Proto::P1_1_2,
    Proto::P1_2_2,
    Proto::P2_2_2,
    Proto::P1_2_2_DTR,
    Proto::P1_1_4,
    Proto::P1_4_4,
    Proto::P4_4_4,
    Proto::P1_4_4_DTR,
    Proto::P1_1_8,
    Proto::P1_8_8,
    Proto::P8_8_8,
    Proto::P1_8_8_DTR,
    Proto::P8_8_8_DTR,
];

/// The protocol of each page program capability bit (bit 16 + index).
pub const PP_PROTOS: [Proto; PP_MAX] = [
    Proto::P1_1_1,
    Proto::P1_1_4,
    Proto::P1_4_4,
    Proto::P4_4_4,
    Proto::P1_1_8,
    Proto::P1_8_8,
    Proto::P8_8_8,
    Proto::P8_8_8_DTR,
];

/// `struct spi_nor_read_command`: one (Fast) Read instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReadCmd {
    /// The opcode.
    pub opcode: u8,
    /// Mode clock cycles after the address (`num_mode_clocks`).
    pub mode_clocks: u8,
    /// Wait states (`num_wait_states`).
    pub wait_states: u8,
    /// The protocol.
    pub proto: Proto,
}

impl ReadCmd {
    /// `spi_nor_set_read_settings`.
    #[must_use]
    pub const fn new(opcode: u8, mode_clocks: u8, wait_states: u8, proto: Proto) -> Self {
        Self {
            opcode,
            mode_clocks,
            wait_states,
            proto,
        }
    }
    /// `spi_nor_set_read_settings_from_bfpt`: a BFPT half-word (opcode in
    /// 15:8, mode clocks in 7:5, wait states in 4:0).
    #[must_use]
    pub const fn from_bfpt(half: u16, proto: Proto) -> Self {
        Self {
            opcode: (half >> 8) as u8,
            mode_clocks: ((half >> 5) & 0x07) as u8,
            wait_states: (half & 0x1f) as u8,
            proto,
        }
    }
    /// The dummy cycles `spi_nor_select_read` merges mode clocks and wait
    /// states into.
    #[must_use]
    pub const fn dummy(&self) -> u8 {
        self.mode_clocks + self.wait_states
    }
}

/// `struct spi_nor_pp_command`: one Page Program instruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PpCmd {
    /// The opcode.
    pub opcode: u8,
    /// The protocol.
    pub proto: Proto,
}

/// The highest set bit of `mask`, if any (`fls(mask) - 1`).
#[must_use]
pub const fn best_bit(mask: u32) -> Option<u32> {
    if mask == 0 { None } else { Some(mask.ilog2()) }
}

/// `spi_nor_select_read`: the fastest read both sides support, as its
/// [`Hwcaps`] bit; `None` when `shared` has no read bit.
#[must_use]
pub const fn select_read(shared: Hwcaps) -> Option<u32> {
    best_bit(shared.0 & HWCAPS_READ_MASK)
}

/// `spi_nor_select_pp`: the fastest page program both sides support, as
/// its index into the PP slots (bit − 16).
#[must_use]
pub const fn select_pp(shared: Hwcaps) -> Option<u32> {
    match best_bit(shared.0 & HWCAPS_PP_MASK) {
        Some(b) => Some(b - 16),
        None => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selection_takes_the_fastest_shared() {
        let flash = Hwcaps::READ | Hwcaps::READ_FAST | Hwcaps::READ_1_1_4 | Hwcaps::PP;
        let ctrl = Hwcaps::READ | Hwcaps::READ_FAST | Hwcaps::READ_1_1_2 | Hwcaps::PP;
        let shared = Hwcaps(flash.0 & ctrl.0);
        assert_eq!(select_read(shared), Some(1));
        assert_eq!(select_pp(shared), Some(0));
        assert_eq!(select_read(Hwcaps::PP), None);
        assert_eq!(select_pp(Hwcaps::READ), None);
        let r = ReadCmd::from_bfpt(0xeb44, Proto::P1_4_4);
        assert_eq!(
            (r.opcode, r.mode_clocks, r.wait_states, r.dummy()),
            (0xeb, 2, 4, 6)
        );
    }
}

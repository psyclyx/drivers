//! I2C messages (`struct i2c_msg`) and adapter functionality
//! (`I2C_FUNC_*`), from `include/uapi/linux/i2c.h`.
//!
//! A transfer is a slice of [`Msg`]s executed as one combined transaction:
//! a START, each message's address and data, a repeated START between
//! messages, a STOP at the end. The read/write direction is the buffer's
//! type ([`Buf::Read`] / [`Buf::Write`]) and the 10-bit flag is the
//! address's, so the two flags Linux keeps beside them cannot disagree.

use crate::addr::Addr;

pure_hw::flags! {
    /// Per-message flags, bit-compatible with Linux `I2C_M_*` (the two
    /// Linux keeps beside these, `I2C_M_RD` and `I2C_M_TEN`, are carried
    /// by [`Buf`] and [`Addr`]).
    pub struct MsgFlags(u16) {
        /// The SMBus emulation asked for a PEC byte (`I2C_CLIENT_PEC`,
        /// which Linux passes through the message flags): with
        /// [`RECV_LEN`](Self::RECV_LEN) the adapter reads one byte more.
        PEC = 2, "I2C_CLIENT_PEC";
        /// The first byte read is a count of bytes that follow, up to
        /// [`I2C_SMBUS_BLOCK_MAX`](crate::smbus::I2C_SMBUS_BLOCK_MAX)
        /// (needs `I2C_FUNC_SMBUS_READ_BLOCK_DATA`).
        RECV_LEN = 10, "I2C_M_RECV_LEN";
        /// Skip the master ACK/NACK on reads (protocol mangling).
        NO_RD_ACK = 11, "I2C_M_NO_RD_ACK";
        /// Treat a NAK from the target as an ACK (protocol mangling).
        IGNORE_NAK = 12, "I2C_M_IGNORE_NAK";
        /// Toggle the R/W# bit on the wire (protocol mangling).
        REV_DIR_ADDR = 13, "I2C_M_REV_DIR_ADDR";
        /// No repeated START before this message (needs `I2C_FUNC_NOSTART`).
        NOSTART = 14, "I2C_M_NOSTART";
        /// Force a STOP after this message (protocol mangling).
        STOP = 15, "I2C_M_STOP";
    }
}

/// `I2C_M_RD`.
pub const I2C_M_RD: u16 = 0x0001;
/// `I2C_M_TEN`.
pub const I2C_M_TEN: u16 = 0x0010;

/// A message's data and direction.
#[derive(Debug, PartialEq, Eq)]
pub enum Buf<'a> {
    /// Bytes to send to the target.
    Write(&'a [u8]),
    /// Bytes to receive from the target; the whole slice is filled (for a
    /// [`MsgFlags::RECV_LEN`] message, the count byte and as many bytes as
    /// it names, plus PEC).
    Read(&'a mut [u8]),
}

/// One message of a transfer (`struct i2c_msg`).
#[derive(Debug, PartialEq, Eq)]
pub struct Msg<'a> {
    /// The target.
    pub addr: Addr,
    /// Modifiers.
    pub flags: MsgFlags,
    /// Data and direction.
    pub buf: Buf<'a>,
}

impl<'a> Msg<'a> {
    /// Send `data` to `addr`.
    #[inline]
    #[must_use]
    pub const fn write(addr: Addr, data: &'a [u8]) -> Self {
        Self {
            addr,
            flags: MsgFlags::NONE,
            buf: Buf::Write(data),
        }
    }

    /// Receive `buf.len()` bytes from `addr`.
    #[inline]
    #[must_use]
    pub fn read(addr: Addr, buf: &'a mut [u8]) -> Self {
        Self {
            addr,
            flags: MsgFlags::NONE,
            buf: Buf::Read(buf),
        }
    }

    /// With extra flags.
    #[inline]
    #[must_use]
    pub fn with_flags(self, flags: MsgFlags) -> Self {
        Self {
            flags: self.flags | flags,
            ..self
        }
    }

    /// Is this a read?
    #[inline(always)]
    #[must_use]
    pub const fn is_read(&self) -> bool {
        matches!(self.buf, Buf::Read(_))
    }

    /// Bytes in the buffer (for a read, the room supplied).
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> usize {
        match &self.buf {
            Buf::Write(b) => b.len(),
            Buf::Read(b) => b.len(),
        }
    }

    /// Is the buffer empty (a zero-length message: SMBus Quick)?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The flags as Linux spells them, `I2C_M_RD` and `I2C_M_TEN` included.
    #[inline]
    #[must_use]
    pub const fn linux_flags(&self) -> u16 {
        let mut f = self.flags.0;
        if self.is_read() {
            f |= I2C_M_RD;
        }
        if self.addr.is_ten_bit() {
            f |= I2C_M_TEN;
        }
        f
    }

    /// The address byte as sent on the wire (`i2c_8bit_addr_from_msg`).
    #[inline]
    #[must_use]
    pub const fn wire_addr(&self) -> u8 {
        let rd = self.is_read() != self.flags.contains(MsgFlags::REV_DIR_ADDR);
        self.addr.wire_byte(rd)
    }
}

pure_hw::flags! {
    /// What an adapter can do, bit-compatible with Linux `I2C_FUNC_*`
    /// (`i2c_algorithm.functionality`).
    pub struct Func(u32) {
        /// Plain I2C messages (`master_xfer`).
        I2C = 0, "I2C_FUNC_I2C";
        /// 10-bit addresses.
        TEN_BIT_ADDR = 1, "I2C_FUNC_10BIT_ADDR";
        /// `IGNORE_NAK`, `REV_DIR_ADDR`, `NO_RD_ACK`, `STOP`.
        PROTOCOL_MANGLING = 2, "I2C_FUNC_PROTOCOL_MANGLING";
        /// SMBus Packet Error Checking.
        SMBUS_PEC = 3, "I2C_FUNC_SMBUS_PEC";
        /// `I2C_M_NOSTART`.
        NOSTART = 4, "I2C_FUNC_NOSTART";
        /// Target (slave) mode.
        SLAVE = 5, "I2C_FUNC_SLAVE";
        /// SMBus 2.0 Block Process Call.
        SMBUS_BLOCK_PROC_CALL = 15, "I2C_FUNC_SMBUS_BLOCK_PROC_CALL";
        /// SMBus Quick Command.
        SMBUS_QUICK = 16, "I2C_FUNC_SMBUS_QUICK";
        /// SMBus Receive Byte.
        SMBUS_READ_BYTE = 17, "I2C_FUNC_SMBUS_READ_BYTE";
        /// SMBus Send Byte.
        SMBUS_WRITE_BYTE = 18, "I2C_FUNC_SMBUS_WRITE_BYTE";
        /// SMBus Read Byte.
        SMBUS_READ_BYTE_DATA = 19, "I2C_FUNC_SMBUS_READ_BYTE_DATA";
        /// SMBus Write Byte.
        SMBUS_WRITE_BYTE_DATA = 20, "I2C_FUNC_SMBUS_WRITE_BYTE_DATA";
        /// SMBus Read Word.
        SMBUS_READ_WORD_DATA = 21, "I2C_FUNC_SMBUS_READ_WORD_DATA";
        /// SMBus Write Word.
        SMBUS_WRITE_WORD_DATA = 22, "I2C_FUNC_SMBUS_WRITE_WORD_DATA";
        /// SMBus Process Call.
        SMBUS_PROC_CALL = 23, "I2C_FUNC_SMBUS_PROC_CALL";
        /// SMBus Block Read (and `I2C_M_RECV_LEN`).
        SMBUS_READ_BLOCK_DATA = 24, "I2C_FUNC_SMBUS_READ_BLOCK_DATA";
        /// SMBus Block Write.
        SMBUS_WRITE_BLOCK_DATA = 25, "I2C_FUNC_SMBUS_WRITE_BLOCK_DATA";
        /// I2C block read with a one-byte register address.
        SMBUS_READ_I2C_BLOCK = 26, "I2C_FUNC_SMBUS_READ_I2C_BLOCK";
        /// I2C block write with a one-byte register address.
        SMBUS_WRITE_I2C_BLOCK = 27, "I2C_FUNC_SMBUS_WRITE_I2C_BLOCK";
        /// SMBus 2.0 Host Notify.
        SMBUS_HOST_NOTIFY = 28, "I2C_FUNC_SMBUS_HOST_NOTIFY";
    }
}

impl Func {
    /// `I2C_FUNC_SMBUS_BYTE`.
    pub const SMBUS_BYTE: Self = Self(Self::SMBUS_READ_BYTE.0 | Self::SMBUS_WRITE_BYTE.0);
    /// `I2C_FUNC_SMBUS_BYTE_DATA`.
    pub const SMBUS_BYTE_DATA: Self =
        Self(Self::SMBUS_READ_BYTE_DATA.0 | Self::SMBUS_WRITE_BYTE_DATA.0);
    /// `I2C_FUNC_SMBUS_WORD_DATA`.
    pub const SMBUS_WORD_DATA: Self =
        Self(Self::SMBUS_READ_WORD_DATA.0 | Self::SMBUS_WRITE_WORD_DATA.0);
    /// `I2C_FUNC_SMBUS_BLOCK_DATA`.
    pub const SMBUS_BLOCK_DATA: Self =
        Self(Self::SMBUS_READ_BLOCK_DATA.0 | Self::SMBUS_WRITE_BLOCK_DATA.0);
    /// `I2C_FUNC_SMBUS_I2C_BLOCK`.
    pub const SMBUS_I2C_BLOCK: Self =
        Self(Self::SMBUS_READ_I2C_BLOCK.0 | Self::SMBUS_WRITE_I2C_BLOCK.0);
    /// `I2C_FUNC_SMBUS_EMUL`: what the SMBus-over-I2C emulation offers on
    /// any I2C adapter.
    pub const SMBUS_EMUL: Self = Self(
        Self::SMBUS_QUICK.0
            | Self::SMBUS_BYTE.0
            | Self::SMBUS_BYTE_DATA.0
            | Self::SMBUS_WORD_DATA.0
            | Self::SMBUS_PROC_CALL.0
            | Self::SMBUS_WRITE_BLOCK_DATA.0
            | Self::SMBUS_I2C_BLOCK.0
            | Self::SMBUS_PEC.0,
    );
    /// `I2C_FUNC_SMBUS_EMUL_ALL`: the emulation on an adapter that also
    /// supports `I2C_M_RECV_LEN`.
    pub const SMBUS_EMUL_ALL: Self =
        Self(Self::SMBUS_EMUL.0 | Self::SMBUS_READ_BLOCK_DATA.0 | Self::SMBUS_BLOCK_PROC_CALL.0);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_values() {
        assert_eq!(Func::SMBUS_EMUL.0, 0x0eff_0008);
        assert_eq!(Func::SMBUS_EMUL_ALL.0, 0x0fff_8008);
        assert_eq!(MsgFlags::RECV_LEN.0, 0x0400);
        assert_eq!(MsgFlags::STOP.0, 0x8000);
        let mut b = [0u8; 2];
        let m = Msg::read(Addr::ten(0x123).unwrap(), &mut b).with_flags(MsgFlags::STOP);
        assert_eq!(m.linux_flags(), 0x8011);
        assert_eq!(m.len(), 2);
        let w = Msg::write(Addr::new(0x50), &[]);
        assert!(w.is_empty() && !w.is_read());
        assert_eq!(w.wire_addr(), 0xa0);
        let r = w.with_flags(MsgFlags::REV_DIR_ADDR);
        assert_eq!(r.wire_addr(), 0xa1);
    }
}

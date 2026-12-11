//! SMBus protocol operations (`i2c_smbus_xfer`'s vocabulary) and Packet
//! Error Checking, from `include/uapi/linux/i2c.h` and
//! `drivers/i2c/i2c-core-smbus.c`.
//!
//! An SMBus operation is an [`Xfer`] (address, PEC, direction, command
//! byte, [`Protocol`]) plus a [`Data`] buffer laid out like Linux's
//! `union i2c_smbus_data`: a byte in `block[0]`, a word little-endian in
//! `block[0..2]`, a block as `[len, bytes...]`. Adapters with SMBus
//! hardware (i801) take that pair as is; [`crate::emulate`] turns it into
//! I2C messages for adapters without.

use crate::addr::Addr;
use crate::error::ErrorKind;
use crate::msg::Func;

/// `I2C_SMBUS_BLOCK_MAX`: the most data bytes an SMBus block carries.
pub const I2C_SMBUS_BLOCK_MAX: usize = 32;

/// Size of [`Data::block`]: the length byte, 32 data bytes and room for a
/// PEC byte (`I2C_SMBUS_BLOCK_MAX + 2`).
pub const DATA_LEN: usize = I2C_SMBUS_BLOCK_MAX + 2;

/// `I2C_SMBUS_READ` / `I2C_SMBUS_WRITE`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum ReadWrite {
    /// `I2C_SMBUS_WRITE` (0).
    Write = 0,
    /// `I2C_SMBUS_READ` (1).
    Read = 1,
}

impl ReadWrite {
    /// Is this a read?
    #[inline(always)]
    #[must_use]
    pub const fn is_read(self) -> bool {
        matches!(self, Self::Read)
    }
}

/// The SMBus protocol (Linux's `size` argument), with Linux's numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum Protocol {
    /// `I2C_SMBUS_QUICK`: the R/W# bit is the data.
    Quick = 0,
    /// `I2C_SMBUS_BYTE`: Send Byte (the command byte is the data) or
    /// Receive Byte.
    Byte = 1,
    /// `I2C_SMBUS_BYTE_DATA`: Write/Read Byte at a command.
    ByteData = 2,
    /// `I2C_SMBUS_WORD_DATA`: Write/Read Word at a command.
    WordData = 3,
    /// `I2C_SMBUS_PROC_CALL`: write a word, read a word back.
    ProcCall = 4,
    /// `I2C_SMBUS_BLOCK_DATA`: Block Write/Read with a length byte.
    BlockData = 5,
    /// `I2C_SMBUS_BLOCK_PROC_CALL`: write a block, read a block back.
    BlockProcCall = 7,
    /// `I2C_SMBUS_I2C_BLOCK_DATA`: I2C block with a one-byte register
    /// address and a caller-chosen length (no length byte on the wire).
    I2cBlockData = 8,
}

impl Protocol {
    /// Every protocol, in Linux's order.
    pub const ALL: [Self; 8] = [
        Self::Quick,
        Self::Byte,
        Self::ByteData,
        Self::WordData,
        Self::ProcCall,
        Self::BlockData,
        Self::BlockProcCall,
        Self::I2cBlockData,
    ];

    /// The functionality bit an adapter must report for this protocol in
    /// this direction (`i2c_check_functionality` as each
    /// `i2c_smbus_*` helper's caller is expected to apply it).
    #[must_use]
    pub const fn func(self, rw: ReadWrite) -> Func {
        let r = rw.is_read();
        match self {
            Self::Quick => Func::SMBUS_QUICK,
            Self::Byte if r => Func::SMBUS_READ_BYTE,
            Self::Byte => Func::SMBUS_WRITE_BYTE,
            Self::ByteData if r => Func::SMBUS_READ_BYTE_DATA,
            Self::ByteData => Func::SMBUS_WRITE_BYTE_DATA,
            Self::WordData if r => Func::SMBUS_READ_WORD_DATA,
            Self::WordData => Func::SMBUS_WRITE_WORD_DATA,
            Self::ProcCall => Func::SMBUS_PROC_CALL,
            Self::BlockData if r => Func::SMBUS_READ_BLOCK_DATA,
            Self::BlockData => Func::SMBUS_WRITE_BLOCK_DATA,
            Self::BlockProcCall => Func::SMBUS_BLOCK_PROC_CALL,
            Self::I2cBlockData if r => Func::SMBUS_READ_I2C_BLOCK,
            Self::I2cBlockData => Func::SMBUS_WRITE_I2C_BLOCK,
        }
    }

    /// Does the operation return data to the caller? (Process calls read
    /// back whatever the direction.)
    #[must_use]
    pub const fn reads(self, rw: ReadWrite) -> bool {
        matches!(self, Self::ProcCall | Self::BlockProcCall) || rw.is_read()
    }

    /// Can PEC apply? (Linux never adds PEC to Quick or I2C block.)
    #[must_use]
    pub const fn pec_capable(self) -> bool {
        !matches!(self, Self::Quick | Self::I2cBlockData)
    }
}

/// One SMBus operation's addressing (`i2c_smbus_xfer`'s arguments but the
/// data).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Xfer {
    /// The target.
    pub addr: Addr,
    /// Use Packet Error Checking (`I2C_CLIENT_PEC`), where the protocol
    /// allows it and the adapter supports it.
    pub pec: bool,
    /// Direction.
    pub rw: ReadWrite,
    /// The command byte (for Send Byte, the byte sent).
    pub command: u8,
    /// The protocol.
    pub protocol: Protocol,
}

impl Xfer {
    /// An operation without PEC.
    #[inline]
    #[must_use]
    pub const fn new(addr: Addr, rw: ReadWrite, command: u8, protocol: Protocol) -> Self {
        Self {
            addr,
            pec: false,
            rw,
            command,
            protocol,
        }
    }

    /// Will PEC actually be used (asked for, and the protocol allows it)?
    #[inline]
    #[must_use]
    pub const fn wants_pec(&self) -> bool {
        self.pec && self.protocol.pec_capable()
    }
}

/// `union i2c_smbus_data`: a byte at `block[0]`, a little-endian word at
/// `block[0..2]`, a block as `[len, data...]`.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Data {
    /// The raw buffer.
    pub block: [u8; DATA_LEN],
}

impl Default for Data {
    fn default() -> Self {
        Self::new()
    }
}

impl core::fmt::Debug for Data {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "Data({:02x?})", &self.block[..])
    }
}

impl Data {
    /// All zeroes.
    #[inline]
    #[must_use]
    pub const fn new() -> Self {
        Self {
            block: [0; DATA_LEN],
        }
    }

    /// Holding a byte.
    #[inline]
    #[must_use]
    pub const fn from_byte(b: u8) -> Self {
        let mut d = Self::new();
        d.block[0] = b;
        d
    }

    /// Holding a word.
    #[inline]
    #[must_use]
    pub const fn from_word(w: u16) -> Self {
        let mut d = Self::new();
        let b = w.to_le_bytes();
        d.block[0] = b[0];
        d.block[1] = b[1];
        d
    }

    /// Holding a block (`[len, bytes...]`); `None` if `bytes` is longer
    /// than [`I2C_SMBUS_BLOCK_MAX`].
    #[must_use]
    pub fn from_block(bytes: &[u8]) -> Option<Self> {
        if bytes.len() > I2C_SMBUS_BLOCK_MAX {
            return None;
        }
        let mut d = Self::new();
        d.block[0] = bytes.len() as u8;
        d.block[1..=bytes.len()].copy_from_slice(bytes);
        Some(d)
    }

    /// A block read request for `len` bytes (I2C block read: the length is
    /// the caller's).
    #[inline]
    #[must_use]
    pub const fn with_len(len: u8) -> Self {
        let mut d = Self::new();
        d.block[0] = len;
        d
    }

    /// The byte.
    #[inline(always)]
    #[must_use]
    pub const fn byte(&self) -> u8 {
        self.block[0]
    }

    /// The word.
    #[inline(always)]
    #[must_use]
    pub const fn word(&self) -> u16 {
        u16::from_le_bytes([self.block[0], self.block[1]])
    }

    /// The block length byte.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> u8 {
        self.block[0]
    }

    /// Is the block empty?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.block[0] == 0
    }

    /// The block's bytes (`block[1..=len]`, the length clamped to
    /// [`I2C_SMBUS_BLOCK_MAX`]).
    #[inline]
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        let n = usize::from(self.block[0]).min(I2C_SMBUS_BLOCK_MAX);
        &self.block[1..=n]
    }
}

/// `__i2c_smbus_xfer`'s argument check: a block length the caller supplies
/// (I2C block either way, block process call, block write) must be
/// `1..=32`.
pub const fn check(xfer: &Xfer, data: &Data) -> Result<(), ErrorKind> {
    let caller_len = match xfer.protocol {
        Protocol::I2cBlockData | Protocol::BlockProcCall => true,
        Protocol::BlockData => !xfer.rw.is_read(),
        _ => false,
    };
    let n = data.block[0] as usize;
    if caller_len && (n == 0 || n > I2C_SMBUS_BLOCK_MAX) {
        return Err(ErrorKind::Invalid);
    }
    Ok(())
}

/// One step of the SMBus CRC-8 (`crc8` in `i2c-core-smbus.c`):
/// polynomial x^8 + x^2 + x + 1, MSB first.
#[inline]
#[must_use]
pub const fn crc8_step(crc: u8, byte: u8) -> u8 {
    const POLY: u16 = 0x1070 << 3;
    let mut data = ((crc ^ byte) as u16) << 8;
    let mut i = 0;
    while i < 8 {
        if data & 0x8000 != 0 {
            data ^= POLY;
        }
        data <<= 1;
        i += 1;
    }
    (data >> 8) as u8
}

/// `i2c_smbus_pec`: the PEC of `bytes`, continuing from `crc`.
#[must_use]
pub const fn pec(mut crc: u8, bytes: &[u8]) -> u8 {
    let mut i = 0;
    while i < bytes.len() {
        crc = crc8_step(crc, bytes[i]);
        i += 1;
    }
    crc
}

/// `i2c_smbus_msg_pec`: the PEC of one message as it goes over the wire,
/// address byte first.
#[inline]
#[must_use]
pub const fn msg_pec(crc: u8, wire_addr: u8, bytes: &[u8]) -> u8 {
    pec(crc8_step(crc, wire_addr), bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc8_table_spot_checks() {
        // SMBus CRC-8 of a single byte is the standard CRC-8 (poly 0x07) table.
        assert_eq!(crc8_step(0, 0x00), 0x00);
        assert_eq!(crc8_step(0, 0x01), 0x07);
        assert_eq!(crc8_step(0, 0x80), 0x89);
        assert_eq!(crc8_step(0, 0xff), 0xf3);
        // "123456789" check value for CRC-8/SMBUS is 0xF4.
        assert_eq!(pec(0, b"123456789"), 0xf4);
    }

    #[test]
    fn data_layout() {
        assert_eq!(Data::from_word(0x1234).block[..2], [0x34, 0x12]);
        assert_eq!(Data::from_word(0xbeef).word(), 0xbeef);
        let d = Data::from_block(&[1, 2, 3]).unwrap();
        assert_eq!(d.len(), 3);
        assert_eq!(d.bytes(), &[1, 2, 3]);
        assert!(Data::from_block(&[0; 33]).is_none());
        assert!(Data::new().is_empty());
    }

    #[test]
    fn check_matches_linux() {
        let a = Addr::new(0x50);
        let w = Xfer::new(a, ReadWrite::Write, 0, Protocol::BlockData);
        assert_eq!(check(&w, &Data::with_len(0)), Err(ErrorKind::Invalid));
        assert_eq!(check(&w, &Data::with_len(33)), Err(ErrorKind::Invalid));
        assert_eq!(check(&w, &Data::with_len(32)), Ok(()));
        let r = Xfer::new(a, ReadWrite::Read, 0, Protocol::BlockData);
        assert_eq!(check(&r, &Data::with_len(0)), Ok(()));
        let i = Xfer::new(a, ReadWrite::Read, 0, Protocol::I2cBlockData);
        assert_eq!(check(&i, &Data::with_len(0)), Err(ErrorKind::Invalid));
        assert!(Xfer { pec: true, ..i }.pec && !Xfer { pec: true, ..i }.wants_pec());
    }

    #[test]
    fn funcs() {
        assert_eq!(
            Protocol::ByteData.func(ReadWrite::Read),
            Func::SMBUS_READ_BYTE_DATA
        );
        assert!(Protocol::ProcCall.reads(ReadWrite::Write));
        assert!(!Protocol::Quick.reads(ReadWrite::Write));
    }
}

//! SMBus over plain I2C: `i2c_smbus_xfer_emulated` in
//! `drivers/i2c/i2c-core-smbus.c`.
//!
//! An adapter that only moves I2C messages (DesignWare, most SoC
//! controllers) still serves SMBus clients: each SMBus operation becomes
//! one write message, or a write and a read joined by a repeated START,
//! with PEC computed and checked in software. The work is split in two
//! pure functions around the transfer, [`plan`] (build the messages'
//! bytes and lengths) and [`finish`] (check PEC, copy the answer into the
//! [`Data`]), so both are proved on their own; [`Emulated`] is the glue
//! that makes any [`I2c`] an [`Smbus`].

use hw::{Diag, Sleep};

use crate::bus::{Adapter, I2c, Smbus, SmbusError};
use crate::error::ErrorKind;
use crate::msg::{Func, Msg, MsgFlags};
use crate::smbus::{Data, I2C_SMBUS_BLOCK_MAX, Protocol, Xfer, check, msg_pec};

/// Size of the first (write) message's buffer: command, length, 32
/// bytes, PEC (`msgbuf0[I2C_SMBUS_BLOCK_MAX + 3]`).
pub const BUF0_LEN: usize = I2C_SMBUS_BLOCK_MAX + 3;
/// Size of the second (read) message's buffer: length, 32 bytes, PEC
/// (`msgbuf1[I2C_SMBUS_BLOCK_MAX + 2]`).
pub const BUF1_LEN: usize = I2C_SMBUS_BLOCK_MAX + 2;

/// The messages an SMBus operation becomes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// One message or two.
    pub nmsgs: usize,
    /// Is the first message a read (Quick read, Receive Byte)?
    pub first_read: bool,
    /// Length of the first message (PEC included when it is the only, write, message).
    pub len0: usize,
    /// Length of the second (read) message, PEC included; for a
    /// [`recv_len`](Self::recv_len) read the bytes before the count is
    /// known (1, or 2 with PEC).
    pub len1: usize,
    /// The read's first byte is a block length (`I2C_M_RECV_LEN`).
    pub recv_len: bool,
    /// PEC is in use.
    pub wants_pec: bool,
    /// PEC over the write message, to continue over the read.
    pub partial_pec: u8,
}

impl Plan {
    /// Does the last message read?
    #[inline]
    #[must_use]
    pub const fn last_is_read(&self) -> bool {
        self.nmsgs == 2 || self.first_read
    }
}

/// Build the message bytes for `xfer` into `buf0` (the write message's
/// buffer) and say how the messages look. Linux's switch in
/// `i2c_smbus_xfer_emulated`, plus `__i2c_smbus_xfer`'s argument check.
pub fn plan(xfer: &Xfer, data: &Data, buf0: &mut [u8; BUF0_LEN]) -> Result<Plan, ErrorKind> {
    check(xfer, data)?;
    let read = xfer.rw.is_read();
    let mut p = Plan {
        nmsgs: if read { 2 } else { 1 },
        first_read: false,
        len0: 1,
        len1: 0,
        recv_len: false,
        wants_pec: xfer.wants_pec(),
        partial_pec: 0,
    };
    buf0[0] = xfer.command;
    match xfer.protocol {
        Protocol::Quick => {
            p.len0 = 0;
            p.first_read = read;
            p.nmsgs = 1;
        }
        Protocol::Byte => {
            if read {
                p.first_read = true;
                p.nmsgs = 1;
            }
        }
        Protocol::ByteData => {
            if read {
                p.len1 = 1;
            } else {
                p.len0 = 2;
                buf0[1] = data.byte();
            }
        }
        Protocol::WordData => {
            if read {
                p.len1 = 2;
            } else {
                p.len0 = 3;
                buf0[1] = data.block[0];
                buf0[2] = data.block[1];
            }
        }
        Protocol::ProcCall => {
            p.nmsgs = 2;
            p.len0 = 3;
            p.len1 = 2;
            buf0[1] = data.block[0];
            buf0[2] = data.block[1];
        }
        Protocol::BlockData => {
            if read {
                p.recv_len = true;
                p.len1 = 1;
            } else {
                let n = usize::from(data.block[0]);
                // `check` bounds n to 1..=32.
                p.len0 = n + 2;
                buf0[1..=n + 1].copy_from_slice(&data.block[..=n]);
            }
        }
        Protocol::BlockProcCall => {
            p.nmsgs = 2;
            let n = usize::from(data.block[0]);
            p.len0 = n + 2;
            buf0[1..=n + 1].copy_from_slice(&data.block[..=n]);
            p.recv_len = true;
            p.len1 = 1;
        }
        Protocol::I2cBlockData => {
            let n = usize::from(data.block[0]);
            if read {
                p.len1 = n;
            } else {
                p.len0 = n + 1;
                buf0[1..=n].copy_from_slice(&data.block[1..=n]);
            }
        }
    }
    if p.wants_pec {
        if !p.first_read {
            let pec = msg_pec(0, xfer.addr.wire_byte(false), &buf0[..p.len0]);
            if p.nmsgs == 1 {
                buf0[p.len0] = pec;
                p.len0 += 1;
            } else {
                p.partial_pec = pec;
            }
        }
        if p.nmsgs == 2 {
            p.len1 += 1;
        } else if p.first_read {
            p.len0 += 1;
        }
    }
    Ok(p)
}

/// After the transfer: check PEC over the read message and move the
/// answer into `data` (the tail of `i2c_smbus_xfer_emulated`). `buf0` is
/// the first message's buffer (which a Receive Byte read into), `buf1`
/// the second's.
pub fn finish(
    p: &Plan,
    xfer: &Xfer,
    buf0: &[u8; BUF0_LEN],
    buf1: &[u8; BUF1_LEN],
    data: &mut Data,
) -> Result<(), ErrorKind> {
    // A received block length is the target's; bound it before it
    // indexes anything.
    let count = usize::from(buf1[0]);
    if p.recv_len && count > I2C_SMBUS_BLOCK_MAX {
        return Err(ErrorKind::Protocol);
    }
    if p.wants_pec && p.last_is_read() {
        let (buf, len): (&[u8], usize) = if p.nmsgs == 2 {
            let len = if p.recv_len { count + 2 } else { p.len1 };
            (&buf1[..], len)
        } else {
            (&buf0[..], p.len0)
        };
        let rpec = buf[len - 1];
        let cpec = msg_pec(p.partial_pec, xfer.addr.wire_byte(true), &buf[..len - 1]);
        if rpec != cpec {
            return Err(ErrorKind::Pec);
        }
    }
    if !xfer.protocol.reads(xfer.rw) {
        return Ok(());
    }
    match xfer.protocol {
        Protocol::Quick => {}
        Protocol::Byte => data.block[0] = buf0[0],
        Protocol::ByteData => data.block[0] = buf1[0],
        Protocol::WordData | Protocol::ProcCall => {
            data.block[0] = buf1[0];
            data.block[1] = buf1[1];
        }
        Protocol::I2cBlockData => {
            let n = usize::from(data.block[0]).min(I2C_SMBUS_BLOCK_MAX);
            data.block[1..=n].copy_from_slice(&buf1[..n]);
        }
        Protocol::BlockData | Protocol::BlockProcCall => {
            data.block[..=count].copy_from_slice(&buf1[..=count]);
        }
    }
    Ok(())
}

/// Any [`I2c`] adapter as an [`Smbus`] one, through Linux's emulation.
///
/// The functionality reported is the inner adapter's: like Linux, an
/// adapter declares the SMBus operations its `master_xfer` can carry
/// (usually [`Func::SMBUS_EMUL`], plus `SMBUS_READ_BLOCK_DATA` and
/// `SMBUS_BLOCK_PROC_CALL` if it implements [`MsgFlags::RECV_LEN`]).
#[derive(Debug)]
pub struct Emulated<B>(pub B);

impl<B: I2c> Adapter for Emulated<B> {
    type Error = SmbusError<B::Error>;
    #[inline]
    fn functionality(&self) -> Func {
        self.0.functionality()
    }
}

impl<B: I2c> Smbus for Emulated<B> {
    async fn smbus_xfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        xfer: &Xfer,
        data: &mut Data,
    ) -> Result<(), Self::Error> {
        let mut buf0 = [0u8; BUF0_LEN];
        let mut buf1 = [0u8; BUF1_LEN];
        let p = plan(xfer, data, &mut buf0).map_err(SmbusError::Smbus)?;
        {
            let a = xfer.addr;
            let m0 = if p.first_read {
                Msg::read(a, &mut buf0[..p.len0])
            } else {
                Msg::write(a, &buf0[..p.len0])
            };
            if p.nmsgs == 1 {
                self.0
                    .transfer(hal, &mut [m0])
                    .await
                    .map_err(SmbusError::Bus)?;
            } else {
                let m1 = if p.recv_len {
                    let mut f = MsgFlags::RECV_LEN;
                    if p.wants_pec {
                        f |= MsgFlags::PEC;
                    }
                    Msg::read(a, &mut buf1[..]).with_flags(f)
                } else {
                    Msg::read(a, &mut buf1[..p.len1])
                };
                self.0
                    .transfer(hal, &mut [m0, m1])
                    .await
                    .map_err(SmbusError::Bus)?;
            }
        }
        finish(&p, xfer, &buf0, &buf1, data).map_err(SmbusError::Smbus)
    }
}

impl<B: I2c> I2c for Emulated<B> {
    #[inline]
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        msgs: &mut [Msg<'_>],
    ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
        let f = self.0.transfer(hal, msgs);
        async move { f.await.map_err(SmbusError::Bus) }
    }

    #[inline]
    fn write_masked8<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        addr: crate::Addr,
        reg: u8,
        mask: u8,
        bits: u8,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
        let f = self.0.write_masked8(hal, addr, reg, mask, bits);
        async move { f.await.map_err(SmbusError::Bus) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::addr::Addr;
    use crate::smbus::{ReadWrite, pec};

    const A: Addr = Addr::new(0x50);

    #[test]
    fn byte_data_read_is_write_then_read() {
        let x = Xfer::new(A, ReadWrite::Read, 0x12, Protocol::ByteData);
        let mut b0 = [0; BUF0_LEN];
        let p = plan(&x, &Data::new(), &mut b0).unwrap();
        assert_eq!((p.nmsgs, p.len0, p.len1, p.first_read), (2, 1, 1, false));
        assert_eq!(b0[0], 0x12);
        let mut b1 = [0; BUF1_LEN];
        b1[0] = 0x77;
        let mut d = Data::new();
        finish(&p, &x, &b0, &b1, &mut d).unwrap();
        assert_eq!(d.byte(), 0x77);
    }

    #[test]
    fn write_word_with_pec_appends_crc() {
        let x = Xfer {
            pec: true,
            ..Xfer::new(A, ReadWrite::Write, 0x01, Protocol::WordData)
        };
        let mut b0 = [0; BUF0_LEN];
        let p = plan(&x, &Data::from_word(0xbeef), &mut b0).unwrap();
        assert_eq!(p.len0, 4);
        assert_eq!(&b0[..3], &[0x01, 0xef, 0xbe]);
        assert_eq!(b0[3], pec(0, &[0xa0, 0x01, 0xef, 0xbe]));
    }

    #[test]
    fn block_read_with_pec_checks_and_copies() {
        let x = Xfer {
            pec: true,
            ..Xfer::new(A, ReadWrite::Read, 0x08, Protocol::BlockData)
        };
        let mut b0 = [0; BUF0_LEN];
        let p = plan(&x, &Data::new(), &mut b0).unwrap();
        assert!(p.recv_len && p.len1 == 2);
        let mut b1 = [0; BUF1_LEN];
        b1[..4].copy_from_slice(&[3, 9, 8, 7]);
        let partial = pec(0, &[0xa0, 0x08]);
        b1[4] = pec(partial, &[0xa1, 3, 9, 8, 7]);
        let mut d = Data::new();
        finish(&p, &x, &b0, &b1, &mut d).unwrap();
        assert_eq!(d.bytes(), &[9, 8, 7]);
        b1[4] ^= 1;
        assert_eq!(finish(&p, &x, &b0, &b1, &mut d), Err(ErrorKind::Pec));
        b1[0] = 33;
        assert_eq!(finish(&p, &x, &b0, &b1, &mut d), Err(ErrorKind::Protocol));
    }
}

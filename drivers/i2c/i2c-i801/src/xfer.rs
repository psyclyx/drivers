//! The transaction engine: `i801_access` and everything under it.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`plan`] (pure) | the dispatch of `i801_access` and the argument checks of `i801_smbus_block_transaction`/`i801_i2c_block_transaction` |
//! | [`classify`] (pure) | `i801_check_post`'s status → errno ladder |
//! | `check_pre` | `i801_check_pre` |
//! | `simple` | `i801_simple_transaction` |
//! | `by_block` | `i801_block_transaction_by_block` |
//! | `byte_by_byte` | `i801_block_transaction_byte_by_byte` (polled) |
//! | `check_post` | `i801_check_post`, the kill sequence |
//! | [`Controller::access`] | `i801_access` |
//! | `Smbus::smbus_xfer` | `__i2c_smbus_xfer`'s retry on arbitration loss around `i801_access` |
//!
//! Every transaction is polled (`i801_wait_intr`, `i801_wait_byte_done`:
//! read `SMBHSTSTS` every `Timeouts::transaction.poll` for at most
//! `Timeouts::transaction.limit`), as Linux does without `FEATURE_IRQ`.

use hw::wait::{self, Waited};
use hw::{Diag, Mmio, PciConfig, Sleep, log};
use i2c::{Adapter, Data, Func, I2C_SMBUS_BLOCK_MAX, Protocol, Smbus, Xfer};

use crate::ctrl::Controller;
use crate::error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use crate::quirks::Features;
use crate::regs::pci::HstCfg;
use crate::regs::{
    AuxCtl, AuxSts, HstCnt, HstSts, I801_BLOCK_DATA, I801_BLOCK_PROC_CALL, I801_BYTE,
    I801_BYTE_DATA, I801_I2C_BLOCK_DATA, I801_PROC_CALL, I801_QUICK, I801_WORD_DATA, SMBAUXCTL,
    SMBAUXSTS, SMBBLKDAT, SMBHSTADD, SMBHSTCMD, SMBHSTCNT, SMBHSTDAT0, SMBHSTDAT1, SMBHSTSTS,
    STATUS_ERROR_FLAGS, STATUS_FLAGS, hstadd,
};

/// `SMBUS_LEN_SENTINEL`: "the block length is not known yet" in a
/// byte-by-byte SMBus block read.
pub const SMBUS_LEN_SENTINEL: u8 = I2C_SMBUS_BLOCK_MAX as u8 + 1;

/// How a transaction moves its data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Quick, byte, word, process call: data in `SMBHSTDAT0/1`.
    Simple,
    /// SMBus block or block process call through the 32-byte buffer
    /// (`SMBAUXCTL_E32B`).
    BlockBuffer,
    /// A block one byte at a time with `BYTE_DONE` handshakes.
    ByteByByte,
}

/// What a transaction will do, decided before the hardware is touched.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Plan {
    /// The transaction type written to `SMBHSTCNT` (`I801_*`).
    pub xact: u8,
    /// How data moves.
    pub mode: Mode,
    /// The `SMBHSTADD` value.
    pub hstadd: u8,
    /// Hardware PEC (`SMBAUXCTL_CRC`) for this transaction.
    pub hwpec: bool,
    /// Set `SMBHSTCFG_I2C_EN` around it (I2C block write).
    pub i2c_en: bool,
    /// The block length known up front (the caller's), or
    /// [`SMBUS_LEN_SENTINEL`] for a byte-by-byte SMBus block read, or 0.
    pub len: u8,
}

/// Decide how to run `xfer` on a controller with `features` (and SPD
/// write disable `spd_wd`), or why not. Pure.
pub fn plan(xfer: &Xfer, data: &Data, features: Features, spd_wd: bool) -> Result<Plan> {
    let Some(addr) = xfer.addr.seven_bit() else {
        return Err(Unsupported::TenBitAddress.into());
    };
    let read = xfer.rw.is_read();
    let hwpec = features.contains(Features::SMBUS_PEC) && xfer.wants_pec();
    let buffer = features.contains(Features::BLOCK_BUFFER);
    let n = data.block[0];
    let block_len_ok = n >= 1 && n as usize <= I2C_SMBUS_BLOCK_MAX;
    let simple = |xact, rd| {
        Ok(Plan {
            xact,
            mode: Mode::Simple,
            hstadd: hstadd(addr, rd),
            hwpec,
            i2c_en: false,
            len: 0,
        })
    };
    match xfer.protocol {
        Protocol::Quick => simple(I801_QUICK, read),
        Protocol::Byte => simple(I801_BYTE, read),
        Protocol::ByteData => simple(I801_BYTE_DATA, read),
        Protocol::WordData => simple(I801_WORD_DATA, read),
        Protocol::ProcCall => simple(I801_PROC_CALL, false),
        Protocol::BlockData | Protocol::BlockProcCall => {
            let proc_call = xfer.protocol == Protocol::BlockProcCall;
            let len = if read && !proc_call {
                SMBUS_LEN_SENTINEL
            } else if block_len_ok {
                n
            } else {
                return Err(Invalid::BlockLength(n).into());
            };
            if proc_call && !buffer {
                return Err(Unsupported::BlockProcCall.into());
            }
            Ok(Plan {
                xact: if proc_call {
                    I801_BLOCK_PROC_CALL
                } else {
                    I801_BLOCK_DATA
                },
                mode: if buffer {
                    Mode::BlockBuffer
                } else {
                    Mode::ByteByByte
                },
                hstadd: hstadd(addr, read && !proc_call),
                hwpec,
                i2c_en: false,
                len: if buffer && read && !proc_call { 0 } else { len },
            })
        }
        Protocol::I2cBlockData => {
            if !block_len_ok {
                return Err(Invalid::BlockLength(n).into());
            }
            if read && !features.contains(Features::I2C_BLOCK_READ) {
                return Err(Unsupported::I2cBlockRead.into());
            }
            Ok(Plan {
                xact: if read {
                    I801_I2C_BLOCK_DATA
                } else {
                    I801_BLOCK_DATA
                },
                mode: Mode::ByteByByte,
                // ICH5 datasheet: R/W# clear even when reading, but with
                // SPD Write Disable the read fails unless it is set.
                hstadd: hstadd(addr, spd_wd && read),
                hwpec,
                i2c_en: !read,
                len: n,
            })
        }
    }
}

/// `i801_check_post` for a completed transaction: the error flags it ended
/// with (`FAILED`, `DEV_ERR`, `BUS_ERR`) and whether `SMBAUXSTS_CRCE` was
/// set, as Linux ranks them (each later test overrides the earlier:
/// `BUS_ERR` > `DEV_ERR` (PEC or no response) > `FAILED`). Pure.
pub const fn classify(flags: u8, crce: bool) -> Result<()> {
    let s = HstSts(flags);
    if s.is_set(HstSts::BUS_ERR) {
        return Err(Error::Device(Fault::ArbitrationLost));
    }
    if s.is_set(HstSts::DEV_ERR) {
        return Err(Error::Device(if crce {
            Fault::Pec
        } else {
            Fault::NoResponse
        }));
    }
    if s.is_set(HstSts::FAILED) {
        return Err(Error::Device(Fault::Killed));
    }
    Ok(())
}

/// How a transaction ended before `check_post` looks at it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Raw {
    /// A wait ran out.
    TimedOut(Waited<Wait>),
    /// The status read all ones.
    Gone,
    /// The target's block count was out of range.
    BadLen(u8),
}

type RawResult = core::result::Result<u8, Raw>;

/// A finished status poll: the wait's own outcome folded into the probe's.
#[inline]
fn settle(r: core::result::Result<RawResult, Waited<Wait>>) -> RawResult {
    r.unwrap_or_else(|w| Err(Raw::TimedOut(w)))
}

impl<M: Mmio, C: PciConfig> Controller<M, C> {
    #[inline]
    fn status(&self) -> HstSts {
        self.regs.read(SMBHSTSTS)
    }

    /// `i801_wait_intr`: `HOST_BUSY` clear and `INTR` or an error flag;
    /// returns the error flags. `what` labels the wait (a transaction, or
    /// the kill sequence).
    async fn wait_intr<H: Sleep + Diag + ?Sized>(&self, hal: &H, what: Wait) -> RawResult {
        let t = self.cfg.timeouts.transaction;
        hal.sleep(t.poll).await;
        settle(
            wait::until(hal, what, t, || {
                let s = self.status();
                if s.0 == 0xff {
                    return Some(Err(Raw::Gone));
                }
                let done = s.0 & (STATUS_ERROR_FLAGS | HstSts(0).with(HstSts::INTR, 1).0);
                (!s.is_set(HstSts::HOST_BUSY) && done != 0).then_some(Ok(done & STATUS_ERROR_FLAGS))
            })
            .await,
        )
    }

    /// `i801_wait_byte_done`: `BYTE_DONE` or an error flag; returns the
    /// error flags. Also ends on `INTR` with the host idle: QEMU's
    /// `pm_smbus` delivers the final byte of an I2C block read that way
    /// (no `BYTE_DONE` once `LAST_BYTE` is set), where Linux's polled loop
    /// would time out; on hardware `INTR` only follows the last handshake,
    /// so this is a superset of Linux's condition.
    async fn wait_byte_done<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> RawResult {
        let t = self.cfg.timeouts.transaction;
        hal.sleep(t.poll).await;
        settle(
            wait::until(hal, Wait::ByteDone, t, || {
                let s = self.status();
                if s.0 == 0xff {
                    return Some(Err(Raw::Gone));
                }
                let done = s.0 & (STATUS_ERROR_FLAGS | 0x80) != 0
                    || (s.is_set(HstSts::INTR) && !s.is_set(HstSts::HOST_BUSY));
                done.then_some(Ok(s.0 & STATUS_ERROR_FLAGS))
            })
            .await,
        )
    }

    /// `i801_check_pre`: refuse a busy host, clear stale status flags and
    /// a stale CRC error.
    fn check_pre<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        let s = self.status();
        if s.0 == 0xff {
            return Err(Error::Gone);
        }
        if s.is_set(HstSts::HOST_BUSY) {
            log!(hal, Error, "SMBus is busy, can't use it!");
            return Err(Fault::Busy.into());
        }
        let stale = s.0 & STATUS_FLAGS;
        if stale != 0 {
            log!(hal, Debug, "clearing status flags ({stale:02x})");
            self.regs.write(SMBHSTSTS, HstSts(stale));
        }
        if self.take_crc_error() {
            log!(hal, Debug, "clearing aux status flag CRCE");
        }
        Ok(())
    }

    /// `i801_check_and_clear_pec_error`: was `CRCE` set (and clear it).
    fn take_crc_error(&self) -> bool {
        if !self.features().contains(Features::SMBUS_PEC) {
            return false;
        }
        let a = self.regs.read(SMBAUXSTS).0 & AuxSts(0).with(AuxSts::CRCE, 1).0;
        if a != 0 {
            self.regs.write(SMBAUXSTS, AuxSts(a));
        }
        a != 0
    }

    /// `i801_transaction`, polled: start `xact` and wait for it.
    async fn transaction<H: Sleep + Diag + ?Sized>(&self, hal: &H, xact: u8) -> RawResult {
        self.regs
            .write(SMBHSTCNT, HstCnt(xact).with(HstCnt::START, 1));
        self.wait_intr(hal, Wait::Transaction).await
    }

    /// `i801_simple_transaction`.
    async fn simple<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        p: &Plan,
        xfer: &Xfer,
        data: &mut Data,
    ) -> RawResult {
        let read = xfer.rw.is_read();
        self.regs.write(SMBHSTADD, p.hstadd);
        match xfer.protocol {
            Protocol::Quick => {}
            Protocol::Byte => {
                if !read {
                    self.regs.write(SMBHSTCMD, xfer.command);
                }
            }
            Protocol::ByteData => {
                if !read {
                    self.regs.write(SMBHSTDAT0, data.byte());
                }
                self.regs.write(SMBHSTCMD, xfer.command);
            }
            Protocol::WordData | Protocol::ProcCall => {
                if !read || xfer.protocol == Protocol::ProcCall {
                    self.regs.write(SMBHSTDAT0, data.block[0]);
                    self.regs.write(SMBHSTDAT1, data.block[1]);
                }
                self.regs.write(SMBHSTCMD, xfer.command);
            }
            _ => unreachable!("plan routes blocks elsewhere"),
        }
        let flags = self.transaction(hal, p.xact).await?;
        if flags != 0 || !xfer.protocol.reads(xfer.rw) {
            return Ok(flags);
        }
        match xfer.protocol {
            Protocol::Byte | Protocol::ByteData => data.block[0] = self.regs.read(SMBHSTDAT0),
            Protocol::WordData | Protocol::ProcCall => {
                data.block[0] = self.regs.read(SMBHSTDAT0);
                data.block[1] = self.regs.read(SMBHSTDAT1);
            }
            _ => {}
        }
        Ok(0)
    }

    /// `i801_get_block_len`: the count the target sent, if legal.
    fn block_len(&self) -> core::result::Result<u8, u8> {
        let n = self.regs.read(SMBHSTDAT0);
        if n == 0 || usize::from(n) > I2C_SMBUS_BLOCK_MAX {
            Err(n)
        } else {
            Ok(n)
        }
    }

    /// `i801_block_transaction_by_block`: the 32-byte buffer.
    async fn by_block<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        p: &Plan,
        xfer: &Xfer,
        data: &mut Data,
    ) -> RawResult {
        self.regs.modify(SMBAUXCTL, |a| a.with(AuxCtl::E32B, 1));
        let write = !xfer.rw.is_read() || xfer.protocol == Protocol::BlockProcCall;
        if write {
            let len = usize::from(p.len);
            self.regs.write(SMBHSTDAT0, p.len);
            let _ = self.regs.read(SMBHSTCNT); // reset the buffer index
            for &b in &data.block[1..=len] {
                self.regs.write(SMBBLKDAT, b);
            }
        }
        let mut r = self.transaction(hal, p.xact).await;
        if r == Ok(0) && xfer.protocol.reads(xfer.rw) {
            r = match self.block_len() {
                Ok(n) => {
                    data.block[0] = n;
                    let _ = self.regs.read(SMBHSTCNT); // reset the buffer index
                    for b in &mut data.block[1..=usize::from(n)] {
                        *b = self.regs.read(SMBBLKDAT);
                    }
                    Ok(0)
                }
                Err(n) => {
                    log!(hal, Error, "illegal SMBus block read size {n}");
                    Err(Raw::BadLen(n))
                }
            };
        }
        self.regs.modify(SMBAUXCTL, |a| a.without(AuxCtl::E32B));
        r
    }

    /// `i801_block_transaction_byte_by_byte`, polled.
    async fn byte_by_byte<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        plan: &Plan,
        xfer: &Xfer,
        data: &mut Data,
    ) -> RawResult {
        let read = xfer.rw.is_read();
        let mut len = plan.len;
        if !read {
            self.regs.write(SMBHSTDAT0, len);
            self.regs.write(SMBBLKDAT, data.block[1]);
        }
        let mut smbcmd = HstCnt(plan.xact);
        if len == 1 && read {
            smbcmd = smbcmd.with(HstCnt::LAST_BYTE, 1);
        }
        self.regs.write(SMBHSTCNT, smbcmd.with(HstCnt::START, 1));
        let byte_done = HstSts(0).with(HstSts::BYTE_DONE, 1);
        let mut i = 1u8;
        while i <= len {
            let flags = self.wait_byte_done(hal).await?;
            if flags != 0 {
                return Ok(flags);
            }
            if len == SMBUS_LEN_SENTINEL {
                match self.block_len() {
                    Ok(count) => {
                        len = count;
                        data.block[0] = count;
                    }
                    Err(bad) => {
                        log!(hal, Error, "illegal SMBus block read size {bad}");
                        // Recover: acknowledge bytes until the host lets go
                        // (unbounded in Linux; bounded here), then INTR.
                        let bound = self.cfg.timeouts.transaction;
                        let drained = wait::until(hal, Wait::Drain, bound, || {
                            let s = self.status();
                            if s.0 == 0xff || !s.is_set(HstSts::HOST_BUSY) {
                                return Some(());
                            }
                            self.regs.write(SMBHSTSTS, byte_done);
                            None
                        })
                        .await;
                        self.regs.write(SMBHSTSTS, HstSts(0).with(HstSts::INTR, 1));
                        return Err(match drained {
                            Ok(()) => Raw::BadLen(bad),
                            Err(w) => Raw::TimedOut(w),
                        });
                    }
                }
            }
            if read {
                data.block[usize::from(i)] = self.regs.read(SMBBLKDAT);
                if i + 1 == len {
                    self.regs
                        .write(SMBHSTCNT, smbcmd.with(HstCnt::LAST_BYTE, 1));
                }
            } else if i < len {
                self.regs.write(SMBBLKDAT, data.block[usize::from(i) + 1]);
            }
            // Signals SMBBLKDAT ready.
            self.regs.write(SMBHSTSTS, byte_done);
            i += 1;
        }
        self.wait_intr(hal, Wait::Transaction).await
    }

    /// `i801_check_post`: a timed-out transaction is killed
    /// (`SMBHSTCNT_KILL`, wait, clear); a finished one's error flags are
    /// ranked by [`classify`], `DEV_ERR` checked against `SMBAUXSTS_CRCE`.
    /// ("No response" is not logged, unlike Linux's `pci_dbg`: a bus scan
    /// would log once per empty address; the error says it.)
    async fn check_post<H: Sleep + Diag + ?Sized>(&self, hal: &H, r: RawResult) -> Result<()> {
        let flags = match r {
            Ok(f) => f,
            Err(Raw::Gone) => return Err(Error::Gone),
            Err(Raw::TimedOut(w)) => {
                // The status the wait gave up on, for the error.
                let last = self.status().0;
                self.kill(hal).await?;
                let mut e = Error::from(w);
                if let Error::Timeout { timeout, .. } = &mut e {
                    timeout.last = Some(u64::from(last));
                }
                return Err(e);
            }
            Err(Raw::BadLen(n)) => {
                // Linux reaches the kill sequence here too (-EPROTO < 0),
                // and reports -ETIMEDOUT; the cause is kept here.
                self.kill(hal).await?;
                return Err(Fault::BadBlockLength(n).into());
            }
        };
        let crce = HstSts(flags).is_set(HstSts::DEV_ERR) && self.take_crc_error();
        let r = classify(flags, crce);
        match r {
            Err(Error::Device(Fault::Killed)) => log!(hal, Error, "transaction failed"),
            Err(Error::Device(Fault::Pec)) => log!(hal, Debug, "PEC error"),
            Err(Error::Device(Fault::ArbitrationLost)) => log!(hal, Debug, "lost arbitration"),
            _ => {}
        }
        r
    }

    /// The kill sequence: `SMBHSTCNT_KILL`, wait for the host to stop,
    /// clear `SMBHSTCNT`.
    async fn kill<H: Sleep + Diag + ?Sized>(&self, hal: &H) -> Result<()> {
        self.regs.write(SMBHSTCNT, HstCnt(0).with(HstCnt::KILL, 1));
        let s = self.wait_intr(hal, Wait::Kill).await;
        self.regs.write(SMBHSTCNT, HstCnt(0));
        match s {
            Err(Raw::Gone) => Err(Error::Gone),
            Ok(f) if HstSts(f).is_set(HstSts::FAILED) => Ok(()),
            _ => {
                log!(hal, Debug, "failed terminating the transaction");
                Ok(())
            }
        }
    }

    /// `i801_access`: one SMBus transaction, without the retry on lost
    /// arbitration (that is [`Smbus::smbus_xfer`]).
    pub async fn access<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        xfer: &Xfer,
        data: &mut Data,
    ) -> Result<()> {
        let p = plan(xfer, data, self.features(), self.spd_write_disabled())?;
        self.check_pre(hal)?;
        self.regs.modify(SMBAUXCTL, |a| {
            if p.hwpec {
                a.with(AuxCtl::CRC, 1)
            } else {
                a.without(AuxCtl::CRC)
            }
        });
        let raw = match (p.mode, xfer.protocol) {
            (Mode::Simple, _) => self.simple(hal, &p, xfer, data).await,
            (Mode::BlockBuffer, _) => {
                self.regs.write(SMBHSTADD, p.hstadd);
                self.regs.write(SMBHSTCMD, xfer.command);
                self.by_block(hal, &p, xfer, data).await
            }
            (Mode::ByteByByte, Protocol::I2cBlockData) => {
                let read = xfer.rw.is_read();
                self.regs.write(SMBHSTADD, p.hstadd);
                if read {
                    // ICH5 datasheet: DATA1 is the command when reading.
                    self.regs.write(SMBHSTDAT1, xfer.command);
                } else {
                    self.regs.write(SMBHSTCMD, xfer.command);
                }
                let hostc = HstCfg(self.pci.read8(crate::regs::pci::SMBHSTCFG));
                if p.i2c_en {
                    self.write_hstcfg(hostc.with(HstCfg::I2C_EN, 1).0);
                }
                let r = self.byte_by_byte(hal, &p, xfer, data).await;
                if p.i2c_en {
                    self.write_hstcfg(hostc.0);
                }
                r
            }
            (Mode::ByteByByte, _) => {
                self.regs.write(SMBHSTADD, p.hstadd);
                self.regs.write(SMBHSTCMD, xfer.command);
                self.byte_by_byte(hal, &p, xfer, data).await
            }
        };
        let r = self.check_post(hal, raw).await;
        if p.hwpec {
            self.regs.modify(SMBAUXCTL, |a| a.without(AuxCtl::CRC));
        }
        // Unlock the SMBus for BIOS/ACPI, clear what is left.
        self.regs
            .write(SMBHSTSTS, HstSts(STATUS_FLAGS).with(HstSts::INUSE_STS, 1));
        // Not in Linux: a data register that read 0xff may be a controller
        // that left the bus after the transaction finished. Only then is
        // the status read again; all ones there (every flag at once, never
        // after the clear above) is `Gone`, not a byte from the target.
        if r.is_ok()
            && xfer.protocol.reads(xfer.rw)
            && data.block.contains(&0xff)
            && self.status().0 == 0xff
        {
            return Err(Error::Gone);
        }
        r
    }
}

impl<M: Mmio, C: PciConfig> Adapter for Controller<M, C> {
    type Error = Error;
    #[inline]
    fn functionality(&self) -> Func {
        self.func()
    }
}

impl<M: Mmio, C: PciConfig> Smbus for Controller<M, C> {
    /// `__i2c_smbus_xfer` over `i801_access`: the core's argument check,
    /// then up to `Retries::arbitration` more attempts after a lost
    /// arbitration, while within `Timeouts::transaction` of the first.
    async fn smbus_xfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        xfer: &Xfer,
        data: &mut Data,
    ) -> Result<()> {
        if i2c::smbus::check(xfer, data).is_err() {
            return Err(Invalid::BlockLength(data.block[0]).into());
        }
        let start = hal.now();
        let mut tries = 0u8;
        loop {
            let r = self.access(hal, xfer, data).await;
            if r != Err(Error::Device(Fault::ArbitrationLost))
                || tries >= self.cfg.retries.arbitration
                || hal.now() - start > self.cfg.timeouts.transaction.limit
            {
                return r;
            }
            tries += 1;
        }
    }
}

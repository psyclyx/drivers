//! Kani bounded proofs for the pure decisions: the transaction plan, the
//! status ladder, the feature rules, `SMBHSTADD` and the BAR choice.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-i2c-i801`. Every harness ranges over all
//! values of its inputs.

#![allow(dead_code)]

use hw::PciConfig;
use i2c::{Addr, Data, I2C_SMBUS_BLOCK_MAX, Protocol, ReadWrite, Xfer};

use crate::ctrl::SmbusBar;
use crate::error::{Error, Fault, Unsupported};
use crate::quirks::{DISABLEABLE, Features, apply_disable, apply_probe};
use crate::regs::{
    I801_BLOCK_DATA, I801_BLOCK_PROC_CALL, I801_I2C_BLOCK_DATA, I801_QUICK, STATUS_ERROR_FLAGS,
    hstadd,
};
use crate::xfer::{Mode, SMBUS_LEN_SENTINEL, classify, plan};

fn any_protocol() -> Protocol {
    let i: u8 = kani::any();
    kani::assume(usize::from(i) < Protocol::ALL.len());
    Protocol::ALL[usize::from(i)]
}

/// For every operation, address width, block length, feature set and
/// `SPD_WD`: `plan` refuses 10-bit addresses, refuses only illegal caller
/// block lengths and the two unsupported combinations, and otherwise
/// yields a transaction type the hardware has, an `SMBHSTADD` holding
/// the address, a mode consistent with the type, and a length that is
/// either the caller's legal one, the sentinel (byte-by-byte SMBus block
/// read only) or 0 (the buffer learns it).
#[kani::proof]
fn plan_is_sound() {
    let ten: bool = kani::any();
    let raw: u16 = kani::any();
    let addr = if ten {
        kani::assume(raw <= 0x3ff);
        Addr::ten(raw).unwrap()
    } else {
        kani::assume(raw <= 0x7f);
        Addr::new(raw as u8)
    };
    let read: bool = kani::any();
    let x = Xfer {
        addr,
        pec: kani::any(),
        rw: if read {
            ReadWrite::Read
        } else {
            ReadWrite::Write
        },
        command: kani::any(),
        protocol: any_protocol(),
    };
    let n: u8 = kani::any();
    let f = Features(kani::any());
    let spd: bool = kani::any();
    match plan(&x, &Data::with_len(n), f, spd) {
        Err(Error::Unsupported(Unsupported::TenBitAddress)) => assert!(ten),
        Err(Error::Invalid(_)) => {
            assert!(!ten);
            assert!(n == 0 || usize::from(n) > I2C_SMBUS_BLOCK_MAX);
            assert!(matches!(
                x.protocol,
                Protocol::BlockData | Protocol::BlockProcCall | Protocol::I2cBlockData
            ));
        }
        Err(Error::Unsupported(u)) => {
            assert!(!ten);
            assert!(
                (u == Unsupported::BlockProcCall && !f.contains(Features::BLOCK_BUFFER))
                    || (u == Unsupported::I2cBlockRead
                        && read
                        && !f.contains(Features::I2C_BLOCK_READ))
            );
        }
        Err(_) => panic!("plan only refuses arguments"),
        Ok(p) => {
            assert!(!ten);
            assert_eq!(u16::from(p.hstadd >> 1), raw);
            assert!(p.xact & !0x1c == 0, "a transaction type, nothing else");
            assert_eq!(p.mode == Mode::Simple, p.xact < I801_BLOCK_DATA);
            if p.mode == Mode::BlockBuffer {
                assert!(f.contains(Features::BLOCK_BUFFER));
            }
            if p.xact == I801_BLOCK_PROC_CALL {
                assert_eq!(p.mode, Mode::BlockBuffer);
            }
            if p.xact == I801_I2C_BLOCK_DATA {
                assert!(read && p.mode == Mode::ByteByByte);
            }
            assert_eq!(p.i2c_en, x.protocol == Protocol::I2cBlockData && !read);
            if p.len == SMBUS_LEN_SENTINEL {
                assert!(x.protocol == Protocol::BlockData && read && p.mode == Mode::ByteByByte);
            } else if p.mode != Mode::Simple && p.len != 0 {
                assert!(usize::from(p.len) <= I2C_SMBUS_BLOCK_MAX && p.len == n);
            }
            assert!(!p.hwpec || f.contains(Features::SMBUS_PEC));
            assert!(!p.hwpec || (p.xact != I801_QUICK && p.xact != I801_I2C_BLOCK_DATA));
        }
    }
}

/// `classify` is Linux's ladder: success iff no error flag; `BUS_ERR`
/// wins over `DEV_ERR`, which wins over `FAILED`.
#[kani::proof]
fn classify_ladder() {
    let s: u8 = kani::any();
    let crce: bool = kani::any();
    let r = classify(s, crce);
    assert_eq!(r.is_ok(), s & STATUS_ERROR_FLAGS == 0);
    if s & 0x08 != 0 {
        assert_eq!(r, Err(Error::Device(Fault::ArbitrationLost)));
    } else if s & 0x04 != 0 {
        assert_eq!(
            r,
            Err(Error::Device(if crce {
                Fault::Pec
            } else {
                Fault::NoResponse
            }))
        );
    } else if s & 0x10 != 0 {
        assert_eq!(r, Err(Error::Device(Fault::Killed)));
    }
}

/// The probe rules never add a feature, keep non-user bits, and keep
/// BLOCK_PROC only with BLOCK_BUFFER and HOST_NOTIFY only with IRQ.
#[kani::proof]
fn feature_rules() {
    let t = Features(kani::any());
    let d = Features(kani::any());
    let a = apply_disable(t, d);
    assert_eq!(a.0 & !t.0, 0);
    assert_eq!(a.0 & !DISABLEABLE.0, t.0 & !DISABLEABLE.0);
    assert!(!a.contains(Features::BLOCK_PROC) || a.contains(Features::BLOCK_BUFFER));
    let p = apply_probe(a, kani::any(), kani::any());
    assert_eq!(p.0 & !a.0, 0);
    assert!(!p.contains(Features::HOST_NOTIFY) || p.contains(Features::IRQ));
}

/// `SMBHSTADD` round-trips every 7-bit address and direction.
#[kani::proof]
fn hstadd_roundtrip() {
    let a: u8 = kani::any();
    kani::assume(a <= 0x7f);
    let r: bool = kani::any();
    let v = hstadd(a, r);
    assert_eq!(v >> 1, a);
    assert_eq!(v & 1 == 1, r);
}

struct Bars([u32; 6]);
impl PciConfig for Bars {
    fn read32(&self, offset: u16) -> u32 {
        let i = usize::from((offset - 0x10) / 4);
        if i < 6 { self.0[i] } else { 0 }
    }
    fn write32(&self, _: u16, _: u32) {}
}

/// The BAR choice: an assigned I/O `SMBBAR` is required; a memory BAR 0
/// wins when present; the I/O port is never 0 and keeps its low bits clear.
#[kani::proof]
fn bar_choice() {
    let b = Bars([kani::any(), kani::any(), 0, 0, kani::any(), 0]);
    let io = b.0[4];
    let b0 = b.0[0];
    match SmbusBar::read_from(&b) {
        Ok(SmbusBar::Io(p)) => {
            assert!(p != 0 && p & 3 == 0);
            assert!(io & 1 == 1);
            assert!(b0 & 1 == 1 || b0 & !0xf == 0);
        }
        Ok(SmbusBar::Mem(addr)) => {
            assert!(b0 & 1 == 0 && addr & 0xf == 0 && addr != 0);
            assert!(io & !3 != 0);
        }
        Err(_) => assert!(
            io & !3 == 0 || (!(b0 & 1 == 0 && b0 & !0xf != 0) && (io & 1 == 0 || io > 0xffff))
        ),
    }
}

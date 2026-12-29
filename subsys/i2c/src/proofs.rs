//! Kani bounded proofs for the pure pieces: addresses, CRC-8, the SMBus
//! argument check and the SMBus-over-I2C emulation.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-i2c`. Symbolic lengths are bounded with
//! `kani::assume` before they index anything; loops carry an explicit
//! `#[kani::unwind(n)]`.

#![allow(dead_code)]

use crate::addr::Addr;
use crate::emulate::{BUF0_LEN, BUF1_LEN, finish, plan};
use crate::error::ErrorKind;
use crate::smbus::{Data, I2C_SMBUS_BLOCK_MAX, Protocol, ReadWrite, Xfer, check, crc8_step};

fn any_protocol() -> Protocol {
    let i: u8 = kani::any();
    kani::assume(usize::from(i) < Protocol::ALL.len());
    Protocol::ALL[usize::from(i)]
}

fn any_xfer() -> Xfer {
    let a: u8 = kani::any();
    kani::assume(a <= 0x7f);
    Xfer {
        addr: Addr::new(a),
        pec: kani::any(),
        rw: if kani::any() {
            ReadWrite::Read
        } else {
            ReadWrite::Write
        },
        command: kani::any(),
        protocol: any_protocol(),
    }
}

/// The address byte carries the 7-bit address in bits 7:1 and the
/// direction in bit 0; a 10-bit address puts its top two bits in the
/// `11110xx` prefix. Validity is Linux's, for every value.
#[kani::proof]
fn addr_wire_byte() {
    let a: u8 = kani::any();
    let read: bool = kani::any();
    match Addr::seven(a) {
        Some(x) => {
            assert!(a <= 0x7f);
            let w = x.wire_byte(read);
            assert_eq!(w >> 1, a);
            assert_eq!(w & 1 == 1, read);
            assert_eq!(x.is_valid(), a != 0);
            assert_eq!(x.is_valid_strict(), (0x08..=0x77).contains(&a));
        }
        None => assert!(a > 0x7f),
    }
    let t: u16 = kani::any();
    match Addr::ten(t) {
        Some(x) => {
            let w = x.wire_byte(read);
            assert_eq!(w & 0xf8, 0xf0);
            assert_eq!(u16::from((w >> 1) & 3), t >> 8);
            assert!(x.is_valid() && x.is_valid_strict() && x.seven_bit().is_none());
        }
        None => assert!(t > 0x3ff),
    }
}

/// `crc8_step` (Linux's 16-bit formulation) equals the textbook
/// MSB-first CRC-8 with polynomial 0x07, for every state and byte.
#[kani::proof]
#[kani::unwind(9)]
fn crc8_is_the_smbus_crc() {
    let crc: u8 = kani::any();
    let b: u8 = kani::any();
    let mut r = crc ^ b;
    let mut i = 0;
    while i < 8 {
        r = if r & 0x80 != 0 {
            (r << 1) ^ 0x07
        } else {
            r << 1
        };
        i += 1;
    }
    assert_eq!(crc8_step(crc, b), r);
}

/// `check` accepts exactly Linux's block lengths.
#[kani::proof]
fn check_block_lengths() {
    let x = any_xfer();
    let n: u8 = kani::any();
    let ok = check(&x, &Data::with_len(n)).is_ok();
    let caller_len = matches!(x.protocol, Protocol::I2cBlockData | Protocol::BlockProcCall)
        || (x.protocol == Protocol::BlockData && !x.rw.is_read());
    assert_eq!(ok, !caller_len || (1..=32).contains(&n));
}

/// For every SMBus operation `plan` either refuses it (only for an
/// illegal block length) or lays out messages that fit their buffers:
/// one or two messages, the second always a read, lengths within
/// `BUF0_LEN`/`BUF1_LEN`, the command first, PEC only where allowed.
#[kani::proof]
#[kani::unwind(36)]
fn emulate_plan_fits() {
    let x = any_xfer();
    let mut d = Data::new();
    d.block[0] = kani::any();
    d.block[1] = kani::any();
    let mut b0 = [0u8; BUF0_LEN];
    match plan(&x, &d, &mut b0) {
        Err(e) => {
            assert_eq!(e, ErrorKind::Invalid);
            assert!(check(&x, &d).is_err());
        }
        Ok(p) => {
            assert!(p.nmsgs == 1 || p.nmsgs == 2);
            assert!(p.len0 <= BUF0_LEN && p.len1 <= BUF1_LEN);
            assert!(!(p.first_read && p.nmsgs == 2));
            assert_eq!(p.wants_pec, x.wants_pec());
            assert!(!p.recv_len || p.nmsgs == 2);
            if p.len0 > 0 && !p.first_read {
                assert_eq!(b0[0], x.command);
            }
            if x.protocol == Protocol::Quick {
                assert!(p.len0 == 0 && p.nmsgs == 1 && p.first_read == x.rw.is_read());
            }
        }
    }
}

/// `finish` never panics and never reads past its buffers, whatever the
/// target sent back (any count byte, any PEC), and refuses a received
/// block count over 32.
#[kani::proof]
#[kani::unwind(36)]
fn emulate_finish_is_total() {
    let x = any_xfer();
    let mut d = Data::new();
    d.block[0] = kani::any();
    let mut b0 = [0u8; BUF0_LEN];
    let Ok(p) = plan(&x, &d, &mut b0) else {
        return;
    };
    let mut b1 = [0u8; BUF1_LEN];
    b1[0] = kani::any();
    b1[1] = kani::any();
    let count = b1[0];
    let r = finish(&p, &x, &b0, &b1, &mut d);
    if p.recv_len && usize::from(count) > I2C_SMBUS_BLOCK_MAX {
        assert_eq!(r, Err(ErrorKind::Protocol));
    }
    if r.is_ok() && p.recv_len {
        assert_eq!(d.block[0], count);
    }
}

//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p pure-i2c-hid`. Each harness states a property over
//! all inputs of the given width; symbolic lengths are bounded with
//! `kani::assume` before they index anything, and loops carry an explicit
//! `#[kani::unwind(n)]`. The quirk table lookup and whole-descriptor scans
//! of realistic size are covered by proptests (`tests/prop.rs`) instead:
//! the first is a loop over a constant table that a proof would only
//! restate, the second is unbounded.

#![allow(dead_code)]

use crate::ctrl::{Config, I2cHid, Input};
use crate::wire::cmd::{
    self, Command, MAX_COMMAND_LEN, Opcode, PowerState, REPORT_ID_ESCAPE, ReportType, WORD,
    format_report, set_report_request,
};
use crate::wire::desc::BCD_VERSION;
use crate::wire::input::{Frame, LENGTH_SIZE, classify, read_size};
use crate::wire::rdesc::{ItemType, Items, ReportSizes};
use crate::wire::{DescError, HidDesc};
use pure_i2c::{Addr, Client};

fn any_report_type() -> ReportType {
    match kani::any::<u8>() % 3 {
        0 => ReportType::Input,
        1 => ReportType::Output,
        _ => ReportType::Feature,
    }
}

/// Every command (opcode in its nibble, type in its 2 bits, any id)
/// encodes to 2 bytes exactly when the id fits the nibble, with the
/// layout of `i2c_hid_encode_command`, and decodes back to itself.
#[kani::proof]
fn command_encode_decode_roundtrip() {
    let op: u8 = kani::any();
    let ty: u8 = kani::any();
    let id: u8 = kani::any();
    kani::assume(op < 16 && ty < 4);
    let c = Command {
        opcode: Opcode(op),
        report_type: ty,
        report_id: id,
    };
    let b = c.encode();
    assert_eq!(c.len() == 2, id < REPORT_ID_ESCAPE);
    assert_eq!(b[1], op);
    if id < REPORT_ID_ESCAPE {
        assert_eq!(b[0], (ty << 4) | id);
    } else {
        assert_eq!(b[0], (ty << 4) | 0x0f);
        assert_eq!(b[2], id);
    }
    assert_eq!(Command::decode(&b[..c.len()]), Some((c, c.len())));
}

/// Decoding any 0..=3 bytes never panics and never claims more bytes than
/// it was given.
#[kani::proof]
fn command_decode_total() {
    let b: [u8; MAX_COMMAND_LEN] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= MAX_COMMAND_LEN);
    if let Some((c, used)) = Command::decode(&b[..n]) {
        assert!(used <= n && (used == 2 || used == 3));
        assert!(c.report_type < 4 && c.opcode.0 < 16);
    } else {
        assert!(n < 2 || (n == 2 && b[0] & 0x0f == 0x0f));
    }
}

/// `RESET`, `SET_POWER` and `GET_REPORT` requests: register first, then the
/// command, then (for `GET_REPORT`) the data register, for every register
/// value, type and id. Checked byte by byte (no slice comparison of
/// symbolic length).
#[kani::proof]
#[kani::unwind(8)]
fn fixed_requests_layout() {
    let cr: u16 = kani::any();
    let dr: u16 = kani::any();
    let id: u8 = kani::any();
    let ty = any_report_type();
    let [c0, c1] = cr.to_le_bytes();
    let [d0, d1] = dr.to_le_bytes();
    let r = cmd::command_request(cr, &Command::RESET);
    let rb = r.as_bytes();
    assert!(rb.len() == 4 && rb[0] == c0 && rb[1] == c1 && rb[2] == 0x00 && rb[3] == 0x01);
    let on = kani::any::<bool>();
    let st = if on {
        PowerState::On
    } else {
        PowerState::Sleep
    };
    let p = cmd::command_request(cr, &Command::set_power(st));
    let pb = p.as_bytes();
    assert!(pb.len() == 4 && pb[2] == st as u8 && pb[3] == 0x08);
    let g = cmd::get_report_request(cr, dr, ty, id);
    let b = g.as_bytes();
    let c = Command::report(Opcode::GET_REPORT, ty, id);
    let e = c.encode();
    let n = c.len();
    assert_eq!(b.len(), WORD + n + WORD);
    assert!(b[0] == c0 && b[1] == c1);
    assert!(b[2] == e[0] && b[3] == e[1]);
    if n == 3 {
        assert_eq!(b[4], id);
    }
    assert!(b[2 + n] == d0 && b[3 + n] == d1);
}

/// `i2c_hid_format_report`: for every id, data up to 4 bytes and output
/// room up to 8, the result is `Some` exactly when it fits, and then the
/// length field equals the bytes produced and the id and data follow.
#[kani::proof]
#[kani::unwind(10)]
fn format_report_exact() {
    let id: u8 = kani::any();
    let data: [u8; 4] = kani::any();
    let dlen: usize = kani::any();
    let room: usize = kani::any();
    kani::assume(dlen <= 4 && room <= 8);
    let mut out = [0u8; 8];
    let need = cmd::report_len(id, dlen);
    match format_report(&mut out[..room], id, &data[..dlen]) {
        None => assert!(room < need),
        Some(n) => {
            assert_eq!(n, need);
            assert_eq!(u16::from_le_bytes([out[0], out[1]]) as usize, n);
            let at = if id != 0 {
                assert_eq!(out[2], id);
                3
            } else {
                2
            };
            assert_eq!(&out[at..n], &data[..dlen]);
        }
    }
}

/// `SET_REPORT` request: `Some` exactly when it fits, of exactly
/// `set_report_request_len` bytes, ending in the formatted report.
#[kani::proof]
#[kani::unwind(16)]
fn set_report_request_exact() {
    let id: u8 = kani::any();
    let cr: u16 = kani::any();
    let dr: u16 = kani::any();
    let ty = any_report_type();
    let data: [u8; 2] = kani::any();
    let dlen: usize = kani::any();
    let room: usize = kani::any();
    kani::assume(dlen <= 2 && room <= 14);
    let mut out = [0u8; 14];
    let need = cmd::set_report_request_len(id, dlen);
    match set_report_request(&mut out[..room], cr, dr, ty, id, &data[..dlen]) {
        None => assert!(room < need),
        Some(n) => {
            assert_eq!(n, need);
            let c = Command::report(Opcode::SET_REPORT, ty, id);
            let head = WORD + c.len() + WORD;
            assert_eq!(
                u16::from_le_bytes([out[head], out[head + 1]]) as usize,
                n - head
            );
            assert_eq!(&out[n - dlen..n], &data[..dlen]);
        }
    }
}

/// `i2c_hid_get_input`'s length rules over every length, read size and
/// quirk combination: a report never claims more bytes than were read
/// (so slicing it out of the buffer cannot fail), `Empty` is exactly a
/// zero length, and without `BAD_INPUT_SIZE` a report's length is the
/// device's.
#[kani::proof]
fn classify_is_in_bounds() {
    let ret: u16 = kani::any();
    let size: u16 = kani::any();
    let bogus: bool = kani::any();
    let bad: bool = kani::any();
    let f = classify(ret, size, bogus, bad);
    assert_eq!(f == Frame::Empty, ret == 0);
    match f {
        Frame::Report { len, clamped } => {
            assert!(len as usize + LENGTH_SIZE <= size as usize);
            if !clamped {
                assert_eq!(len as usize + LENGTH_SIZE, ret as usize);
            } else {
                assert!(bad);
            }
        }
        Frame::Bogus => assert!(bogus && ret == 0xffff),
        Frame::Incomplete { claimed } => {
            assert_eq!(claimed, ret);
            assert!(ret as usize > size as usize || (ret as usize) < LENGTH_SIZE);
        }
        Frame::Empty => {}
    }
}

/// The input read size is `min(wMaxInputLength, buffer)` for every pair.
#[kani::proof]
fn read_size_is_min() {
    let max: u16 = kani::any();
    let buf: usize = kani::any();
    let n = read_size(max, buf);
    assert_eq!(n as usize, (max as usize).min(buf));
}

/// The sync interrupt entry over any frame of up to 8 bytes: never
/// panics, a report always lies inside the frame, and a pending reset is
/// cleared exactly by a zero length.
#[kani::proof]
fn on_input_is_total() {
    let frame: [u8; 8] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 8);
    let mut dev = I2cHid::new(Client::new(Addr::new(0x2c)), Config::new(1)).unwrap();
    let pending: bool = kani::any();
    if pending {
        dev.force_reset_pending_for_proofs();
    }
    let i = dev.on_input(&frame[..n]);
    if let Some(r) = i.report(&frame[..n]) {
        assert!(r.len() + LENGTH_SIZE <= n);
    }
    if let Input::Report { len, .. } = i {
        assert!(len + LENGTH_SIZE <= n);
    }
    let zero = n >= 2 && frame[0] == 0 && frame[1] == 0;
    assert_eq!(i == Input::ResetAck, pending && zero);
    assert_eq!(dev.reset_pending(), pending && !zero);
}

/// The HID descriptor decodes and re-encodes losslessly for all 30-byte
/// inputs, and validation is Linux's two checks in Linux's order.
#[kani::proof]
#[kani::unwind(32)]
fn desc_roundtrip_and_validate() {
    let b: [u8; HidDesc::SIZE] = kani::any();
    let d = HidDesc::from_bytes(&b);
    assert_eq!(d.encode(), b);
    let v = u16::from_le_bytes([b[2], b[3]]);
    let l = u16::from_le_bytes([b[0], b[1]]);
    let r = d.validate();
    if v != BCD_VERSION {
        assert_eq!(r, Err(DescError::Version(v)));
    } else if l != 30 {
        assert_eq!(r, Err(DescError::Length(l)));
    } else {
        assert_eq!(r, Ok(()));
    }
    let rl = u16::from_le_bytes([b[4], b[5]]);
    assert_eq!(d.report_desc_len().is_ok(), rl != 0 && rl <= 4096);
}

/// The item tokenizer over any 6 bytes: terminates, and its items tile
/// the input exactly (each item's data starts right after its prefix, the
/// next item right after its data), or it stops at a truncated tail.
#[kani::proof]
#[kani::unwind(8)]
fn items_tile_the_input() {
    let b: [u8; 6] = kani::any();
    let mut at = 0usize;
    for it in Items::new(&b) {
        match it {
            Ok(i) => {
                let head = if i.kind == ItemType::Long { 3 } else { 1 };
                at += head + i.data.len();
                assert!(at <= b.len());
            }
            Err(t) => {
                assert_eq!(t.0, at);
                at = b.len();
            }
        }
    }
    assert_eq!(at, b.len());
}

/// `ReportSizes::scan` over any 4 bytes never panics, and whatever it
/// finds has a wire length of at least the length field.
#[kani::proof]
#[kani::unwind(6)]
fn scan_is_total() {
    let b: [u8; 4] = kani::any();
    if let Ok(s) = ReportSizes::scan(&b) {
        for r in s.reports() {
            assert!(s.wire_len(r) >= 2);
        }
    }
}

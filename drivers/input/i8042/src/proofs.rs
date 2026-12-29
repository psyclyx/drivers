//! Kani bounded proofs for the pure functions of this crate.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`); run with
//! `scripts/kani.sh -p halos-i8042`. Each harness states a property over
//! *all* inputs of the given width, so where the proptests sample, these
//! exhaust.

use crate::atkbd::{
    Leds, calculate_xl_bit, compat_scancode, default_keycode, need_xlate, repeat_rate_param,
};
use crate::ctrl::{Port, classify, has_data};
use crate::psmouse::{rate_param, resolution_param};
use crate::regs::Status;
use crate::wire::Cmd;
use crate::wire::mouse::{
    MouseEvent, MouseProtocol, decode_packet, encode_packet, standard_motion,
};
use crate::wire::set2::{ATKBD_KEYMAP_SIZE, ATKBD_UNXLATE_TABLE, xlate};

/// The command word round-trips for every opcode and every count that
/// fits, and `with_results` touches only the result nibble.
#[kani::proof]
fn cmd_roundtrip() {
    let opcode: u8 = kani::any();
    let params: u8 = kani::any();
    let results: u8 = kani::any();
    kani::assume(params < 16 && results < 16);
    let c = Cmd::new(opcode, params, results);
    assert_eq!(c.opcode(), opcode);
    assert_eq!(c.params(), usize::from(params));
    assert_eq!(c.results(), usize::from(results));
    let n: u8 = kani::any();
    kani::assume(n < 16);
    let w = c.with_results(n);
    assert_eq!(w.results(), usize::from(n));
    assert_eq!(w.params(), usize::from(params));
    assert_eq!(w.opcode(), opcode);
    let port: u8 = kani::any();
    assert_eq!(Cmd::MUX_SEND.mux(port).opcode(), 0x90 + (port & 3));
}

/// `classify` routes by `AUXDATA`, keeps the data byte unless a MUX error
/// rewrites it to `0xfe`, and the MUX port is bits 7:6.
#[kani::proof]
fn classify_routing() {
    let status: u8 = kani::any();
    let data: u8 = kani::any();
    let notimeout: bool = kani::any();
    let s = Status(status);
    let b = classify(s, data, false, notimeout, None);
    assert_eq!(b.data, data);
    assert_eq!(b.port == Port::Aux, status & 0x20 != 0);
    assert_eq!(b.flags.parity, status & 0x80 != 0);
    assert_eq!(b.flags.timeout, status & 0x40 != 0 && !notimeout);
    // The driver only ever remembers a port it decoded from bits 7:6 or
    // validated in `aux_write`.
    let last: Option<u8> = kani::any();
    kani::assume(last.is_none_or(|l| l < 4));
    let m = classify(s, data, true, notimeout, last);
    if status & 0x20 != 0 {
        match m.port {
            Port::Mux(p) => {
                if status & 0x04 == 0 {
                    assert_eq!(p, (status >> 6) & 3);
                    assert_eq!(m.data, data);
                    assert!(!m.flags.timeout && !m.flags.parity);
                } else {
                    assert!(p < 4);
                    assert!(m.flags.timeout || m.flags.parity || m.data == data);
                }
            }
            _ => panic!("aux byte on a mux controller is a mux byte"),
        }
    } else {
        assert_eq!(m.port, Port::Kbd);
    }
    assert_eq!(has_data(s), status & 1 != 0 && status != 0xff);
}

/// `compat_scancode` always indexes the keymap; the translated keymap is
/// `set2[unxlate[..]]` below `0x100` and zero above.
#[kani::proof]
fn compat_scancode_and_keymap() {
    let set: u8 = kani::any();
    kani::assume(set == 2 || set == 3);
    let emul: u8 = kani::any();
    kani::assume(emul <= 2);
    let code: u8 = kani::any();
    let s = compat_scancode(set, emul, code);
    assert!(usize::from(s) < ATKBD_KEYMAP_SIZE);
    if set == 2 {
        assert_eq!(s & 0x7f, u16::from(code & 0x7f));
        assert_eq!(s & 0x100 != 0, code & 0x80 != 0);
        assert_eq!(s & 0x80 != 0, emul == 1);
    }
    let translated: bool = kani::any();
    let k = default_keycode(set, translated, s);
    if set == 2 && translated && s >= 0x100 {
        assert_eq!(k, 0);
    }
}

/// `xlate` is the inverse of `atkbd_unxlate_table` on every set-1 code
/// with a set-2 counterpart (F7's folded code excepted).
#[kani::proof]
#[kani::unwind(130)]
fn xlate_inverts_unxlate() {
    let s1: u8 = kani::any();
    kani::assume(s1 >= 1 && s1 < 128 && s1 != 0x41);
    let s2 = ATKBD_UNXLATE_TABLE[usize::from(s1)];
    assert_eq!(xlate(s2), s1);
    assert_eq!(xlate(0x83), 0x41);
}

/// `need_xlate`/`calculate_xl_bit`: a make of a colliding key sets its
/// bit and a break clears it; protocol bytes are then (not) stripped
/// accordingly; `0xe0`/`0xe1` are never stripped.
#[kani::proof]
#[kani::unwind(8)]
fn xl_bits() {
    let xl: u8 = kani::any();
    let code: u8 = kani::any();
    let after = calculate_xl_bit(xl, code);
    if code & 0x80 == 0 {
        assert_eq!(after & !xl, after & !xl & 0x3f);
        assert!(after | xl == after || after == xl);
    }
    assert!(!need_xlate(xl, 0xe0) && !need_xlate(xl, 0xe1));
    // A byte outside the table is always a scancode.
    kani::assume(!matches!(
        code,
        0xaa | 0xff | 0xfa | 0xfe | 0xf1 | 0xf2 | 0xe0 | 0xe1
    ));
    assert!(need_xlate(xl, code));
}

/// Standard mouse motion is in `-255..=255` for every packet (a zero byte
/// reads as 0 whatever its sign bit), and the
/// encoder/decoder round-trip holds for every in-range event.
#[kani::proof]
fn mouse_packets() {
    let p: [u8; 3] = kani::any();
    let (dx, dy) = standard_motion(&p);
    assert!((-255..=255).contains(&dx));
    assert!((-255..=255).contains(&dy));
    let dx: i16 = kani::any();
    let dy: i16 = kani::any();
    kani::assume((-255..=255).contains(&dx) && (-255..=255).contains(&dy));
    let dz: i8 = kani::any();
    kani::assume((-7..=7).contains(&dz));
    let buttons: u8 = kani::any();
    let which: u8 = kani::any();
    kani::assume(which < 3);
    let proto = [
        MouseProtocol::Ps2,
        MouseProtocol::IntelliMouse,
        MouseProtocol::Explorer,
    ][usize::from(which)];
    let buttons = if proto == MouseProtocol::Explorer {
        buttons & 0x1f
    } else {
        buttons & 7
    };
    let dz = if proto == MouseProtocol::Ps2 { 0 } else { dz };
    let want = MouseEvent {
        dx,
        dy,
        dz,
        dh: 0,
        buttons,
    };
    let pkt = encode_packet(proto, want);
    assert_eq!(decode_packet(proto, &pkt[..proto.packet_size()]), want);
    assert_eq!(pkt[0] & 0x08, 0x08);
}

/// The small parameter encoders: LEDs round-trip, repeat rate rounds up
/// within the tables, resolution and rate pick table entries.
#[kani::proof]
#[kani::unwind(34)]
fn parameter_encoders() {
    let p: u8 = kani::any();
    assert_eq!(Leds::from_param(p).param(), p & 7);
    let period: u16 = kani::any();
    let delay: u16 = kani::any();
    let (b, per, del) = repeat_rate_param(period, delay);
    assert!(per >= period.min(500) && per <= 500 && per >= 33);
    assert!(del >= delay.min(1000) && del <= 1000 && del >= 250);
    assert!(b & 0x1f < 32 && b >> 5 < 4);
    let res: u32 = kani::any();
    let (rp, r) = resolution_param(res);
    assert!(rp <= 3 && r == 25 << rp);
    let rate: u32 = kani::any();
    let rr = rate_param(rate);
    assert!(matches!(rr, 200 | 100 | 80 | 60 | 40 | 20 | 10 | 0));
    assert!(u32::from(rr) <= rate);
}

/// `ps2_interrupt` over every exchange state, NAK flag, outstanding count
/// (at most the 8-byte command buffer), byte and disposition: it never
/// indexes out of the buffer, the count never grows, a byte reaches the
/// protocol layer only from `Idle` or from an ACK wait under
/// `PASS_NOACK`, and an ACK wait ends only on an answer Linux accepts
/// (ACK, NAK, ERR after a NAK, a WAITID id) or an error disposition.
#[kani::proof]
fn ps2_receive_total() {
    use crate::ps2::{AckMode, Disposition, Expect, Ps2Dev, Ps2State, RxByte, RxFlags};
    let expect = match kani::any::<u8>() % 3 {
        0 => Expect::Nothing,
        1 => Expect::First,
        _ => Expect::Rest,
    };
    let state = match kani::any::<u8>() % 4 {
        0 => Ps2State::Idle,
        1 => Ps2State::Ack { then: expect },
        2 => Ps2State::Response { first: true },
        _ => Ps2State::Response { first: false },
    };
    let mode = match kani::any::<u8>() % 3 {
        0 => AckMode::Plain,
        1 => AckMode::WaitId,
        _ => AckMode::PassNoAck,
    };
    let resend: bool = kani::any();
    let cmdcnt: u8 = kani::any();
    kani::assume(cmdcnt <= 8);
    let disp = match kani::any::<u8>() % 3 {
        0 => Disposition::Process,
        1 => Disposition::Ignore,
        _ => Disposition::Error,
    };
    let data: u8 = kani::any();
    let mut d = Ps2Dev::from_parts(state, mode, resend, cmdcnt);
    let out = d.receive(
        RxByte {
            data,
            flags: RxFlags::NONE,
        },
        disp,
    );
    assert!(d.cmdcnt() <= cmdcnt);
    if out.is_some() {
        assert!(disp == Disposition::Process);
        assert!(
            state == Ps2State::Idle
                || (matches!(state, Ps2State::Ack { .. }) && mode == AckMode::PassNoAck)
        );
    }
    if matches!(state, Ps2State::Ack { .. })
        && disp == Disposition::Process
        && !matches!(d.state(), Ps2State::Ack { .. })
    {
        let id = mode == AckMode::WaitId && matches!(data, 0x00 | 0x03 | 0x04);
        assert!(data == 0xfa || data == 0xfe || (data == 0xfc && resend) || id);
    }
}

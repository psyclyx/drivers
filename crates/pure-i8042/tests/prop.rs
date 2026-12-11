//! Property tests: the pure codecs against their models, and the decoder
//! against the model's translation.

use proptest::prelude::*;
use pure_i8042::atkbd::{KbdDecoder, KbdEvent, compat_scancode, default_keycode};
use pure_i8042::ctrl::{Port, classify};
use pure_i8042::ps2::{RxByte, RxFlags};
use pure_i8042::psmouse::MouseDecoder;
use pure_i8042::regs::Status;
use pure_i8042::wire::mouse::{decode_packet, encode_packet};
use pure_i8042::wire::set2::{ATKBD_SET2_KEYCODE, ATKBD_UNXLATE_TABLE, xlate};
use pure_i8042::wire::{Cmd, MouseEvent, MouseProtocol};

fn feed(d: &mut KbdDecoder, bytes: &[u8]) -> Vec<KbdEvent> {
    bytes.iter().filter_map(|&b| d.receive_byte(b)).collect()
}

proptest! {
    /// A set-2 key with a set-1 counterpart decodes to the same keycode
    /// through a translating controller (the model's `xlate`) and a direct
    /// one, make and break alike.
    #[test]
    fn translated_and_raw_agree(idx in 1usize..128) {
        let s2 = ATKBD_UNXLATE_TABLE[idx];
        prop_assume!(s2 != 0 && idx != 0x41);
        let keycode = ATKBD_SET2_KEYCODE[usize::from(s2)];
        prop_assume!(keycode != 0 && keycode != 255);
        let mut raw = KbdDecoder::new(false);
        raw.enable();
        let mut xl = KbdDecoder::new(true);
        xl.enable();
        let r = feed(&mut raw, &[s2, 0xf0, s2]);
        let t = feed(&mut xl, &[xlate(s2), xlate(s2) | 0x80]);
        prop_assert_eq!(r.len(), 2);
        prop_assert_eq!(t.len(), 2);
        for (a, b) in r.iter().zip(t.iter()) {
            let (KbdEvent::Key { keycode: ka, release: ra, .. }, KbdEvent::Key { keycode: kb, release: rb, .. }) = (a, b) else {
                return Err(TestCaseError::fail(format!("{a:?} vs {b:?}")));
            };
            prop_assert_eq!(ka, kb);
            prop_assert_eq!(ra, rb);
            prop_assert_eq!(*ka, keycode);
        }
    }

    /// `compat_scancode` always indexes the 512-entry keymap, and the
    /// default keycode lookup never panics for any set/emul/code.
    #[test]
    fn compat_scancode_in_range(set in 2u8..=3, emul in 0u8..=2, code: u8, translated: bool) {
        let s = compat_scancode(set, emul, code);
        prop_assert!(usize::from(s) < 512);
        let _ = default_keycode(set, translated, s);
    }

    /// A mouse packet encodes and decodes back for every protocol.
    #[test]
    fn mouse_packet_roundtrip(dx in -255i16..=255, dy in -255i16..=255, dz in -7i8..=7, buttons in 0u8..32, proto in 0u8..3) {
        let protocol = [MouseProtocol::Ps2, MouseProtocol::IntelliMouse, MouseProtocol::Explorer][usize::from(proto)];
        let buttons = if protocol == MouseProtocol::Explorer { buttons } else { buttons & 7 };
        let dz = if protocol == MouseProtocol::Ps2 { 0 } else { dz };
        let want = MouseEvent { dx, dy, dz, dh: 0, buttons };
        let p = encode_packet(protocol, want);
        prop_assert_eq!(decode_packet(protocol, &p[..protocol.packet_size()]), want);
        // The decoder state machine agrees byte by byte.
        let mut d = MouseDecoder::new();
        d.protocol = protocol;
        d.set_state(pure_i8042::psmouse::MouseState::Activated);
        let mut got = None;
        for &b in &p[..protocol.packet_size()] {
            if let pure_i8042::psmouse::MouseRx::Packet(e) = d.receive_byte(b) {
                got = Some(e);
            }
        }
        prop_assert_eq!(got, Some(want));
    }

    /// `classify` puts a byte on the interface the status names and
    /// carries the error bits exactly.
    #[test]
    fn classify_follows_status(status: u8, data: u8, notimeout: bool) {
        let s = Status(status | 0x01);
        let b = classify(s, data, false, notimeout, None);
        prop_assert_eq!(b.port, if status & 0x20 != 0 { Port::Aux } else { Port::Kbd });
        prop_assert_eq!(b.data, data);
        prop_assert_eq!(b.flags.parity, status & 0x80 != 0);
        prop_assert_eq!(b.flags.timeout, status & 0x40 != 0 && !notimeout);
        // MUX: aux bytes name their port in bits 7:6.
        let b = classify(s, data, true, notimeout, None);
        if status & 0x20 != 0 {
            let Port::Mux(p) = b.port else { return Err(TestCaseError::fail("not mux")); };
            prop_assert_eq!(p, (status >> 6) & 3);
            if status & 0x04 == 0 {
                prop_assert_eq!(b.flags, RxFlags::NONE);
                prop_assert_eq!(b.data, data);
            }
        } else {
            prop_assert_eq!(b.port, Port::Kbd);
        }
    }

    /// The command word encodes and decodes for every count.
    #[test]
    fn cmd_roundtrip(opcode: u8, params in 0u8..16, results in 0u8..16, n in 0u8..16) {
        let c = Cmd::new(opcode, params, results);
        prop_assert_eq!(c.opcode(), opcode);
        prop_assert_eq!(c.params(), usize::from(params));
        prop_assert_eq!(c.results(), usize::from(results));
        prop_assert_eq!(c.with_results(n).results(), usize::from(n));
        prop_assert_eq!(c.with_results(n).params(), usize::from(params));
    }

    /// A disabled decoder drops everything; an idle PS/2 state passes data.
    #[test]
    fn disabled_decoder_drops(bytes in prop::collection::vec(any::<u8>(), 0..32)) {
        let mut d = KbdDecoder::new(true);
        prop_assert!(feed(&mut d, &bytes).is_empty());
        let mut k = pure_i8042::Keyboard::new(false);
        for &b in &bytes {
            let _ = k.receive_byte(RxByte { data: b, flags: RxFlags::NONE });
        }
        prop_assert!(!k.busy());
    }
}

//! Packet boundaries, firmware parsing and power arbitration.
use crate::{
    Unsupported,
    ibs::{Action, Ibs, Policy, Tx},
    qca::{Carried, Chip, Versions, WCN786X},
    wire::{
        Decoder, Frame, Protocol, Signal,
        bcm::Hcd,
        peri::{Event, Request, Subsystem},
        qca::{Baud, Mode, Nvm, Version},
    },
};
use hw::{Instant, time::ms};

#[kani::proof]
#[kani::unwind(7)]
fn receive_prefix() {
    let mut buf = [0; 4];
    let mut rx = Decoder::new(&mut buf, Protocol::Qca).unwrap();
    let input: [u8; 5] = kani::any();
    for b in input {
        let at_boundary = rx.idle();
        rx.slot()[0] = b;
        if let Ok(Some(f)) = rx.advance(1) {
            assert!(rx.idle());
            match f {
                Frame::Hci(kind, n) => {
                    let packet = rx.packet(f).unwrap();
                    assert_eq!(packet.bytes.len(), n);
                    assert_eq!(kind.payload_len(packet.bytes), Some(n - kind.header_len()));
                }
                Frame::Ibs(signal) => {
                    assert!(at_boundary);
                    assert_eq!(signal as u8, b);
                }
                Frame::Diagnostic(..) | Frame::Peripheral(_) => panic!(),
            }
        }
        assert!(rx.needed() > 0 && rx.needed() <= 4);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn hcd_extent() {
    let n: u8 = kani::any();
    let bytes = [0x4c, 0xfc, n, 0, 0, 0, 0];
    let parsed = Hcd::parse(&bytes);
    assert_eq!(parsed.is_ok(), n == 4);
    if let Ok(hcd) = parsed {
        let mut records = hcd.commands();
        let (op, data) = records.next().unwrap();
        assert_eq!(op.0, 0xfc4c);
        assert_eq!(data.len(), 4);
        assert!(records.next().is_none());
    }
}
#[kani::proof]
#[kani::unwind(19)]
fn baud_bijection() {
    let code: u8 = kani::any();
    let value = Baud::parse(code);
    assert_eq!(value.is_some(), code < 18);
    if let Some(baud) = value {
        assert_eq!(baud.code(), code);
        assert_eq!(Baud::new(baud.rate()), Some(baud));
    }
}
#[kani::proof]
fn final_segment() {
    let code: u8 = kani::any();
    let mode = Mode::parse(code);
    assert_eq!(mode.is_ok(), code < 4);
    if let Ok(mode) = mode {
        assert!(mode.vendor(true));
        assert_eq!(mode.vendor(false), code & 1 == 0);
    }
}
#[kani::proof]
fn version_event() {
    let input: [u8; 14] = kani::any();
    let rom = u16::from_le_bytes([input[8], input[9]]);
    let soc = u32::from_le_bytes([input[10], input[11], input[12], input[13]]);
    let result = Version::parse(&input);
    assert_eq!(
        result.is_ok(),
        input[0] == 0 && input[1] == 2 && rom != 0 && soc != 0
    );
    if let Ok(id) = result {
        assert_eq!(id.rom, rom);
        assert_eq!(id.soc, soc);
        assert_eq!(id.suffix(), (input[9] << 4) | (input[8] & 0xf));
    }
}
/// Only an HCI tag of three bytes, all there is room for, is accepted, and
/// only its sleep bit and its speed change. The next proof has all other
/// lengths.
#[kani::proof]
#[kani::unwind(3)]
fn nvm_hci_fits() {
    let v: [u8; 11] = kani::any();
    nvm_hci_extent([
        2, 15, 0, 0, 17, 0, 3, 0, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10],
    ]);
}
#[kani::proof]
#[kani::unwind(3)]
fn nvm_hci_does_not_fit() {
    let v: [u8; 13] = kani::any();
    kani::assume(v[0] != 3 || v[1] != 0);
    nvm_hci_extent([
        2, 15, 0, 0, 17, 0, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10],
        v[11], v[12],
    ]);
}
fn nvm_hci_extent(mut input: [u8; 19]) {
    let before = input;
    let length = u16::from_le_bytes([before[6], before[7]]);
    let sleep: bool = kani::any();
    let updated = Nvm::prepare(&mut input, Baud::BOOT, sleep).is_ok();
    assert_eq!(updated, length == 3);
    // Any byte. To compare all in a loop takes a bound for loops that the
    // one over the tags does not need.
    let i: usize = kani::any();
    kani::assume(i < input.len());
    if updated {
        assert!(i >= 16 || input[i] == before[i]);
        assert_eq!(input[16] & 127, before[16] & 127);
        assert_eq!(input[16] >> 7, u8::from(sleep));
        assert_eq!(input[17], before[17]);
        assert_eq!(input[18], 0);
    } else {
        assert_eq!(input[i], before[i]);
    }
}
#[kani::proof]
fn wake_requires_grant() {
    let mut ibs = Ibs::new(Policy {
        retransmit: ms(100),
        idle: ms(2000),
        attempts: 3,
    });
    let requested: bool = kani::any();
    let now = Instant::from_nanos(kani::any());
    if requested {
        ibs.sent(now, Signal::Wake);
    }
    let byte: u8 = kani::any();
    if let Some(signal) = Signal::parse(byte) {
        ibs.received(now, signal);
    }
    let granted = requested && byte == 0xfc;
    assert_eq!(ibs.tx() == Tx::Awake, granted);
    assert_eq!(
        ibs.action(now, true, false).unwrap() == Action::Data,
        granted
    );
    assert_eq!(ibs.receiving(), byte == 0xfd);
    assert_eq!(ibs.ack_pending(), byte == 0xfd);
}
#[kani::proof]
fn version_completion() {
    let input: [u8; 15] = kani::any();
    let rom = u16::from_le_bytes([input[9], input[10]]);
    let soc = u32::from_le_bytes([input[11], input[12], input[13], input[14]]);
    let result = Version::parse_complete(&input);
    assert_eq!(
        result.is_ok(),
        input[0] == 0 && input[1] == 0x19 && rom != 0 && soc != 0
    );
    if let Ok(id) = result {
        assert_eq!((id.rom, id.soc), (rom, soc));
    }
    // One byte less or a vendor event's layout is no completion.
    assert!(Version::parse_complete(&input[..14]).is_err());
}
#[kani::proof]
#[kani::unwind(21)]
fn nvm_speed_byte_by_family() {
    let mut input: [u8; 19] = kani::any();
    input[..8].copy_from_slice(&[2, 15, 0, 0, 17, 0, 3, 0]);
    let before = input;
    let baud = Baud::parse(17).unwrap();
    let later: bool = kani::any();
    let prepared = if later {
        Nvm::prepare_wcn7850(&mut input, baud, true)
    } else {
        Nvm::prepare(&mut input, baud, true)
    };
    assert!(prepared.is_ok());
    assert_eq!(input[16], before[16] | 0x80);
    assert_eq!(input[17], if later { 17 } else { before[17] });
    assert_eq!(input[18], if later { before[18] } else { 17 });
}
#[kani::proof]
#[kani::unwind(35)]
fn nvm_of_wcn786x() {
    // HCI tag, then the sleep tag.
    let mut input: [u8; 33] = kani::any();
    input[..8].copy_from_slice(&[2, 29, 0, 0, 17, 0, 3, 0]);
    input[19..23].copy_from_slice(&[27, 0, 2, 0]);
    let before = input;
    let sleep: bool = kani::any();
    let baud = Baud::parse(15).unwrap();
    let done = Nvm::prepare_wcn786x(&mut input, baud, sleep, None).is_ok();
    assert!(done);
    let mut expected = before;
    expected[17] = 15;
    expected[32] = (before[32] & 0xfe) | u8::from(sleep);
    assert!(input == expected);
}
#[kani::proof]
#[kani::unwind(12)]
fn peripheral_requests_declare_their_length() {
    let data: [u8; 4] = kani::any();
    let n: usize = kani::any_where(|&n| n <= 4);
    let core = if kani::any() {
        Subsystem::Peripheral
    } else {
        Subsystem::Security
    };
    let request = match kani::any_where(|&k: &u8| k < 8) {
        0 => Request::Version(core),
        1 => Request::Segment(core, &data[..n]),
        2 => Request::Arbitrate(core),
        3 => Request::Label(core),
        4 => Request::Board,
        5 => Request::Activate(kani::any()),
        6 => Request::Speed(Baud::BOOT),
        _ => Request::Reset,
    };
    let mut out = [0; 12];
    let total = request.encode(&mut out).unwrap();
    let (op, code) = request.id();
    assert_eq!((out[0], out[1], out[5]), (0x31, 0, code));
    assert_eq!(u16::from_le_bytes([out[2], out[3]]), op);
    assert_eq!(usize::from(out[4]) + 5, total);
    assert!(request.encode(&mut out[..total - 1]).is_none());
}
#[kani::proof]
fn peripheral_events_are_bounded() {
    let input: [u8; 12] = kani::any();
    let n: usize = kani::any_where(|&n| n <= 12);
    match Event::parse(&input[..n]) {
        None => {}
        Some(event) => {
            assert!(n >= 5 && input[1] == 0xff && usize::from(input[2]) + 3 == n);
            assert_eq!(input[3], 0xf0);
            if let Event::Complete { status, data, .. } = event {
                assert_eq!((input[4], input[8]), (1, status));
                assert_eq!(data.len(), n - 10);
            }
        }
    }
}
#[kani::proof]
fn carried_steps_are_opt_in() {
    let (carried, wanted) = (Carried(kani::any()), Carried(kani::any()));
    let any: bool = kani::any();
    let chip = Chip::Wcn786x {
        carried,
        versions: if any { Versions::Any } else { Versions::Listed },
    };
    let granted = wanted.0 & !carried.0 == 0;
    assert_eq!(chip.grants(wanted), granted);
    match chip.require(wanted) {
        Ok(()) => assert!(granted),
        Err(e) => {
            let missing = Carried(wanted.0 & !carried.0);
            assert!(e == Unsupported::Carried(missing).into());
        }
    }
    let soc: u32 = kani::any();
    assert_eq!(chip.accepts(soc), any || WCN786X.contains(&soc));
    assert!(Chip::Wcn7850.require(wanted).is_ok() && Chip::Wcn7850.accepts(soc));
}

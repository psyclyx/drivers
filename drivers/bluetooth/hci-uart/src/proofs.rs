//! Packet boundaries, firmware parsing and power arbitration.
use crate::{
    ibs::{Action, Ibs, Policy, Tx},
    wire::{
        Decoder, Frame, Protocol, Signal,
        bcm::Hcd,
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
                Frame::Diagnostic(_, _) => panic!(),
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
#[kani::proof]
#[kani::unwind(21)]
fn nvm_hci_extent() {
    let mut input: [u8; 19] = kani::any();
    input[..6].copy_from_slice(&[2, 15, 0, 0, 17, 0]);
    let before = input;
    let length = u16::from_le_bytes([before[6], before[7]]);
    let sleep: bool = kani::any();
    let updated = Nvm::prepare(&mut input, Baud::BOOT, sleep).is_ok();
    assert_eq!(updated, length == 3);
    if updated {
        assert_eq!(&input[..16], &before[..16]);
        assert_eq!(input[16] & 127, before[16] & 127);
        assert_eq!(input[16] >> 7, u8::from(sleep));
        assert_eq!(input[17], before[17]);
        assert_eq!(input[18], 0);
    } else {
        assert_eq!(input, before);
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

//! DSP offsets, conversion tables and serial field bounds.
use crate::{
    dsp::{Command, FirmwareState},
    otp, spi_port, wire,
};
#[kani::proof]
fn otp_bits() {
    let words: [u32; 32] = kani::any();
    let bit: u16 = kani::any();
    let width: u8 = kani::any();
    if let Some(value) = otp::bits(&words, bit, width) {
        assert!(width >= 1 && width <= 32);
        assert!(u32::from(bit) + u32::from(width) <= 1024);
        assert!((u64::from(value) >> width) == 0);
        let i: u8 = kani::any();
        kani::assume(i < width);
        let source = usize::from(bit) + usize::from(i);
        assert_eq!((value >> i) & 1, (words[source / 32] >> (source % 32)) & 1);
    }
}
#[kani::proof]
fn boost() {
    let cap: u16 = kani::any();
    let peak: u16 = kani::any();
    let mv: u16 = kani::any();
    let b = wire::Boost {
        inductor_nh: kani::any(),
        capacitor_uf: cap,
        peak_ma: peak,
        voltage_mv: Some(mv),
        sharing: wire::Sharing::Active,
    };
    if let Some(c) = b.encode() {
        assert!(cap != 0);
        assert!(c.slope & !0xff03 == 0);
        assert!(c.peak >= 16 && c.peak <= 74);
        let actual = u16::from(c.peak - 16) * 50 + 1600;
        assert!(actual <= peak && peak - actual < 50);
        let actual = 2500 + u16::from(c.voltage.unwrap()) * 50;
        assert!(actual <= mv && mv - actual < 50);
    }
}
#[kani::proof]
fn clocks_and_rates() {
    let hz: u32 = kani::any();
    if let Some((pll, monitor)) = wire::clocks(hz) {
        assert!(pll < 64 && monitor < 1 << 24);
    }
    if let Some(r) = wire::rate(hz) {
        assert!(r < 32 && hz <= 192_000);
    }
}
#[kani::proof]
fn volume() {
    let db: i16 = kani::any();
    let gain: u8 = kani::any();
    let level = wire::Level {
        volume: Some(db),
        gain,
    };
    if let Some((v, g)) = level.encode() {
        assert!((-816..=96).contains(&db) && gain <= 20);
        assert!(v & !0x3ff8 == 0);
        assert_eq!(g >> 5, u32::from(gain));
        let signed = ((v.cast_signed()) << 18) >> 21;
        assert_eq!(signed, i32::from(db));
    }
}
#[kani::proof]
fn spi_and_mailbox() {
    let addr: u32 = kani::any();
    let read: bool = kani::any();
    let [a, b, c, d, e, f] = spi_port::header(addr, read);
    assert!(e == 0 && f == 0);
    assert_eq!(a >> 7, u8::from(read));
    assert_eq!(u32::from_be_bytes([a & 127, b, c, d]), addr & 0x7fff_ffff);
    let cmd = match addr & 3 {
        0 => Command::Pause,
        1 => Command::Resume,
        2 => Command::Reinit,
        _ => Command::Stop,
    };
    let state = cmd.expected();
    assert_eq!(FirmwareState::parse(state as u32), Some(state));
}

#[kani::proof]
#[kani::unwind(6)]
fn tdm_slots() {
    let slots: u8 = kani::any();
    let rx: [u8; 2] = kani::any();
    let tx: [u8; 4] = kani::any();
    let stream = wire::Stream {
        rate_hz: 48_000,
        width: 32,
        word: 24,
        slots,
        rx,
        tx: [
            Some(wire::Tx {
                slot: tx[0],
                source: wire::Source::Current,
            }),
            None,
            Some(wire::Tx {
                slot: tx[2],
                source: wire::Source::Dsp1,
            }),
            Some(wire::Tx {
                slot: tx[3],
                source: wire::Source::Supply,
            }),
        ],
        protocol: wire::Format::DspA,
        master: kani::any(),
        invert_frame: kani::any(),
        invert_bit: kani::any(),
        reference: wire::Clock {
            source: wire::Reference::Master,
            hz: 12_288_000,
        },
    };
    if let Ok(f) = stream.fields() {
        assert!(rx[0] != rx[1] && slots <= 64 && rx[0] < slots && rx[1] < slots);
        assert_eq!(f.rx.to_le_bytes(), [rx[0], rx[1], 0, 0]);
        assert!(tx[0] != tx[2] && tx[2] != tx[3] && tx[3] != tx[0]);
        assert!(tx[0] < slots && tx[2] < slots && tx[3] < slots);
        assert_eq!(f.tx.to_le_bytes(), [tx[0], 0, tx[2], tx[3]]);
        assert_eq!(f.adcs, 0x2100);
        assert!(f.dsp && f.lanes == 13);
        assert!(f.format & !0xffff_0755 == 0);
    }
}

#[kani::proof]
fn mixer_position() {
    let position: u16 = kani::any();
    let gain: u8 = kani::any();
    let level = crate::Level::from_mixer(position, gain);
    assert_eq!(level.is_some(), position <= 913 && gain <= 20);
    if let Some(l) = level {
        assert_eq!(l.mixer(), Some(position));
        let (vol, amp) = l.encode().unwrap();
        let expected = if position < 817 {
            position + 0x4cf
        } else {
            position - 817
        };
        assert_eq!(vol, u32::from(expected) << 3);
        assert_eq!(amp, u32::from(gain) << 5);
    }
}
#[kani::proof]
fn automatic_ramp_boundary() {
    use crate::ramp::{
        Device::{Receiver, Speaker},
        automatic,
    };
    let timeout: u16 = kani::any();
    let elapsed_ms: u32 = kani::any();
    let elapsed = hw::time::ms(u64::from(elapsed_ms));
    assert_eq!(
        automatic(Receiver, Speaker, elapsed, timeout),
        timeout == u16::MAX || elapsed_ms < u32::from(timeout)
    );
    assert!(!automatic(Speaker, Receiver, elapsed, timeout));
}

#[kani::proof]
fn runtime_current_ceiling() {
    let peak_ma: u16 = kani::any();
    let request: u16 = kani::any();
    let boost = crate::Boost {
        peak_ma,
        inductor_nh: 1000,
        capacitor_uf: 47,
        voltage_mv: None,
        sharing: crate::Sharing::Independent,
    };
    let code = boost.limit(request);
    assert_eq!(
        code.is_some(),
        (800..=4500).contains(&request) && request <= peak_ma
    );
    if let Some(v) = code {
        let result = 800 + u16::from(v) * 50;
        assert!(result <= request && request - result < 50);
        if let Some(fields) = boost.encode() {
            assert!(v <= fields.peak);
        }
    }
}
#[kani::proof]
fn exact_parameter_word_count() {
    let bytes: [u8; 16] = kani::any();
    let length: u8 = kani::any();
    kani::assume(length <= 16);
    let count = u32::from_be_bytes(bytes[..4].try_into().unwrap());
    let parsed = crate::update::Parameters::parse(&bytes[..usize::from(length)]);
    assert_eq!(
        parsed.is_ok(),
        matches!(length, 8 | 12 | 16) && count == u32::from(length / 4)
    );
}

#[kani::proof]
fn unrecognized_active_sources_are_isolated() {
    use crate::irq::{Irq, MBOX_WR, PROTECTION};
    let status: [u32; 4] = kani::any();
    let mask: [u32; 4] = kani::any();
    let active = core::array::from_fn(|i| status[i] & !mask[i]);
    let irq = Irq {
        active,
        status,
        event: None,
    };
    let i = usize::from(kani::any::<u8>() & 3);
    let known = [PROTECTION, MBOX_WR, 2, 2][i];
    let hidden = irq.unhandled()[i];
    assert_eq!(hidden & (known | mask[i]), 0);
    assert_eq!((status[i] & !known) & !(mask[i] | hidden), 0);
    assert_eq!(hidden & !status[i], 0);
}

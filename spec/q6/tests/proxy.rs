//! AFE host port ABI vectors, virtual DAI names and pulse encoding.
mod common;
use common::{encode, words};
use q6::{
    Command, Direction, Error, Layout, Reply, Service, Tone,
    afe::{Dtmf, Interface, Port, Proxy, ProxyDai, ProxyOp, ProxyStatus, Pulse},
};

#[test]
fn virtual_dais_reverse_afe_direction() {
    for (index, dai) in [ProxyDai::Capture, ProxyDai::Playback, ProxyDai::Capture2]
        .into_iter()
        .enumerate()
    {
        let virtual_id = 0xf0 + index as u16;
        assert_eq!(dai as u16, virtual_id);
        let port = dai.port();
        assert_eq!(ProxyDai::from_linux(virtual_id), Ok(dai));
        assert_eq!(ProxyDai::from_linux(virtual_id - 16), Err(Error::Port));
        assert_eq!(Port::new(0x2000 + index as u16), Ok(port));
        assert_ne!(port.direction(), dai.direction());
        assert_eq!(dai.direction() == Direction::Playback, index == 1);
        for (op, opcode, id) in [
            (ProxyOp::Register, 0x0001_00e0, 1),
            (ProxyOp::Unregister, 0x0001_00e1, 0),
        ] {
            let (c, b) = encode(&Proxy { port, op });
            assert_eq!(
                (c.source, c.destination, c.opcode, c.reply),
                (id, id, opcode, Reply::Basic)
            );
            assert_eq!(b, words(&[u32::from(port.id())]));
        }
    }
    // The second physical TX port has no corresponding AP data path.
    assert_eq!(Port::new(0x2003).unwrap().direction(), Direction::Capture);
    assert_eq!(ProxyDai::from_linux(0xf3), Err(Error::Port));
    assert_eq!(ProxyStatus::parse(&[0, 32, 0, 0, 0]), Err(Error::Length));
    assert_eq!(ProxyStatus::parse(&[1, 32, 4, 0]), Err(Error::Field));
}

#[test]
fn host_period_geometry() {
    let mut pcm = ProxyDai::Playback.linux(16_000, 2, 320).unwrap();
    assert_eq!(pcm.dai(), ProxyDai::Playback);
    assert_eq!(pcm.frames(), 80);
    assert_eq!(pcm.period(), 320);
    assert_eq!(pcm.media().bits, 16);
    // Low and high thresholds are measured from opposite sides.
    pcm.low = 72;
    let cfg = pcm.config(Layout::Legacy);
    let b = encode(&cfg).1;
    assert_eq!(
        &b[28..52],
        &words(&[1, 0x0001_0010, 0x00a0_0140, 72, 16_000, 2])
    );
    assert!(b[52..].iter().all(|n| *n == 0));
    pcm.high = 30;
    pcm.interleaved = false;
    let b = encode(&pcm.config(Layout::Instances)).1;
    assert_eq!(
        &b[36..60],
        &words(&[1, 16, 0x00a0_0140, 0x001e_0048, 16_000, 2])
    );
    pcm.jitter = 0;
    assert_eq!(
        pcm.config(Layout::Legacy).encode(&mut [0; 300]),
        Err(Error::Length)
    );
}

#[test]
fn reject_out_of_range_or_fractional_frames() {
    use ProxyDai::{Capture, Playback};
    for (dai, width, limit) in [(Capture, 6, 12_288), (Playback, 8, 3072)] {
        assert!(dai.linux(8000, width, limit).is_ok());
        assert_eq!(dai.linux(8000, width + 1, limit), Err(Error::Channel));
        assert_eq!(dai.linux(8000, 0, limit), Err(Error::Channel));
        assert_eq!(dai.linux(8000, 2, limit + 4), Err(Error::Length));
        assert_eq!(dai.linux(8000, 2, 252), Err(Error::Length));
        assert_eq!(dai.linux(48_000, 3, 256), Err(Error::Length));
        assert_eq!(dai.linux(44_100, 1, 256), Err(Error::Format));
    }
    let mut cfg = Playback.linux(8000, 2, 512).unwrap().config(Layout::Legacy);
    cfg.media.bits = 24;
    assert_eq!(cfg.encode(&mut [0; 256]), Err(Error::Format));
    cfg.media.bits = 16;
    cfg.interface = Interface::Proxy(30, 2, 0, 0, true);
    assert_eq!(cfg.encode(&mut [0; 256]), Err(Error::Length));
}

fn digit() -> Pulse {
    Pulse {
        tone: Tone::for_symbol(b'#').unwrap(),
        duration: 100,
        gain: 0x4030,
    }
}
#[test]
fn tone_vectors() {
    let port = Port::new(0xb032).unwrap();
    let mut tone = Dtmf {
        port,
        pulse: Some(digit()),
    };
    let (c, b) = encode(&tone);
    assert_eq!(
        (c.source, c.destination, c.service, c.opcode, c.reply),
        (0, 0, Service::Afe, 0x0001_0102, Reply::Basic)
    );
    let freq = 0x03ad_05c5;
    assert_eq!(b, words(&[100, 0, freq, 0x0001_4030, 0xb032]));
    tone.pulse = Some(Pulse {
        duration: u16::MAX,
        ..digit()
    });
    assert_eq!(
        encode(&tone).1,
        words(&[u32::MAX, u32::MAX, freq, 0x0001_4030, 0xb032])
    );
    tone.pulse = None;
    assert_eq!(encode(&tone).1, words(&[0, 0, 0, 1 << 16, 0xb032]));
}

#[test]
fn invalid_tone_or_destination() {
    for c in 0..=u8::MAX {
        assert_eq!(
            Tone::for_symbol(c).is_some(),
            b"1234567890ABCD*#".contains(&c)
        );
    }
    let cmd = |id, pulse| {
        Dtmf {
            port: Port::new(id).unwrap(),
            pulse: Some(pulse),
        }
        .encode(&mut [0; 20])
    };
    assert_eq!(cmd(0xb031, digit()), Err(Error::Port));
    assert_eq!(cmd(0x8002, digit()), Err(Error::Port));
    assert_eq!(
        cmd(
            0xb032,
            Pulse {
                duration: 0,
                ..digit()
            }
        ),
        Err(Error::Field)
    );
    let wrong = Tone {
        low: 697,
        high: 1208,
    };
    assert_eq!(
        cmd(
            0xb032,
            Pulse {
                tone: wrong,
                ..digit()
            }
        ),
        Err(Error::Field)
    );
}

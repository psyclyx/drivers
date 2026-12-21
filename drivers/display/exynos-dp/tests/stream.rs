//! Timing, stream interrupts, PCM pacing and security-provider handoff.
mod common;
use common::*;
use dma_model::Model;
use exynos_dp::{
    Audio, AudioState, Cipher, Error, Events, Fault, Format, Invalid, Monitor, Picture, Product,
    Sampling, State, Unsupported, Wait, regs as r,
};
use exynos_dp_model::{Fault as F, resources};
use hw::{
    Kind,
    time::{ms, us},
};

#[test]
fn video_configuration_and_nonoverlapping_infoframes() {
    let (s, mut c) = world();
    train(&s, &mut c);
    let v = mode();
    let product = Product {
        vendor: *b"Vendor  ",
        product: *b"Display Source  ",
        source: 9,
    };
    s.run(c.video(&s, v, Some(product))).unwrap();
    let t = v.transport(SOURCE).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(r::HTOTAL), 2200);
        assert_eq!(m.get(r::VTOTAL), 1125);
        assert_eq!(m.get(r::HACTIVE), 1920);
        assert_eq!(m.get(r::VACTIVE), 1080);
        assert_eq!(m.get(r::HFRONT), 88);
        assert_eq!(m.get(r::HBACK), 148);
        assert_eq!(m.get(r::MVID_MASTER), 37_125);
        assert_eq!(m.get(r::NVID_MASTER), 807_975);
        assert_eq!(m.get(r::MVID), 148_500);
        assert_eq!(m.get(r::ACTIVE_INTEGER.at(1, 16)), t.whole);
        assert_eq!(m.get(r::ACTIVE_FRACTION.at(1, 16)), t.fraction);
        assert_eq!(m.get(r::INFO_SEND), 5);
        assert_eq!(m.get(r::AVI_PACKET), 0x0008_2812);
        assert_eq!(m.get(r::SPD_PACKET), u32::from_le_bytes(*b"Vend"));
        assert_eq!(m.get(r::SPD_PACKET.at(6, 4)), 9);
        assert_eq!(m.get(r::AUDIO_PACKET), 0);
    });
    c.stop_video(&s).unwrap();
    let start = s.now();
    s.run(c.video(&s, v, None)).unwrap();
    assert!(s.now().since(start) >= ms(20));
    assert_eq!(s.with_device(|m, _| m.get(r::INFO_SEND)), 4);
    c.stop_video(&s).unwrap();
    clean(&s, &mut c);
}
#[test]
fn invalid_timing_does_not_program_stream() {
    let (s, mut c) = world();
    train(&s, &mut c);
    s.clear_trace();
    let mut v = mode();
    v.mode.hsync_start = 2;
    assert_eq!(s.run(c.video(&s, v, None)), Err(Invalid::Mode.into()));
    v = mode();
    v.mode.interlace = true;
    assert_eq!(
        s.run(c.video(&s, v, None)),
        Err(Unsupported::Interlace.into())
    );
    v = mode();
    v.mode.clock_khz = u32::MAX;
    assert_eq!(s.run(c.video(&s, v, None)), Err(Invalid::Bandwidth.into()));
    assert_eq!(s.trace().len(), 0);
    clean(&s, &mut c);
}
#[test]
fn longhop_failure_rolls_back_and_patterns_are_selectable() {
    let (s, mut c) = world();
    train(&s, &mut c);
    s.with_device(|m, _| m.inject(F::LongHop));
    assert!(matches!(
        s.run(c.video(&s, mode(), None)),
        Err(Error::Timeout {
            waiting_for: Wait::LongHop,
            ..
        })
    ));
    assert_eq!(c.state(), State::Trained);
    s.with_device(|m, _| {
        assert_eq!(m.get(r::FUNCTION) & 16, 0);
        m.clear();
    });
    for picture in [Picture::LimitedSquare, Picture::Bars, Picture::Raster] {
        let mut v = mode();
        v.picture = picture;
        s.run(c.video(&s, v, None)).unwrap();
        s.with_device(|m, _| {
            let bist = m.get(r::VIDEO_BIST);
            assert_eq!(bist & 8 != 0, picture == Picture::Bars);
            assert_eq!(bist & 0x2_0000 != 0, picture == Picture::LimitedSquare);
            assert_eq!(
                m.get(r::VIDEO_CONTROL) & 128 != 0,
                picture == Picture::LimitedSquare
            );
        });
        c.stop_video(&s).unwrap();
    }
    clean(&s, &mut c);
}
#[test]
fn pcm_start_events_refill_wrap_and_stop() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let mut dma = Model::default();
    let p = playback();
    let irq = c.irq_handle();
    c.common_irqs(0xf02).unwrap();
    s.run(c.start_audio(&s, &mut dma, p)).unwrap();
    assert_eq!(c.stop_video(&s), Err(Invalid::State.into()));
    assert_eq!(
        s.run(c.stop(&s, &mut resources(&s))),
        Err(Invalid::State.into())
    );
    s.with_device(|m, _| {
        assert_eq!(m.get(r::MAUD_MASTER), 48_000);
        assert_eq!(m.get(r::MAUD), 994);
        assert_eq!(m.get(r::NAUD), 32768);
        assert_eq!(m.get(r::AUDIO_CONTROL), 0x4002_0020);
        assert_eq!(m.get(r::AUDIO_PACKET), 0x0d11);
        assert_eq!(m.get(r::INFO_SEND), 12);
        m.raise(Events {
            common: 0x800,
            video: 0x381,
            audio: 0x80,
            pcs: false,
        });
    });
    assert!(s.irq_asserted());
    let events = irq.take_irq().unwrap();
    assert_eq!(events.events.video, 0x380);
    assert!(!s.irq_asserted());
    s.with_device(|m, _| assert_eq!(m.get(r::VIDEO_IRQ), 1));
    let notice = c.on_irq(events).unwrap();
    assert!(notice.vsync && notice.audio_error && notice.video_error && notice.check_link);
    for i in 0..7 {
        assert_eq!(dma.advance(64), Ok(1));
        assert_eq!(
            c.completed(&dma).unwrap().addr,
            p.ring.buffer.addr.offset(u64::from(i % 4) * 64)
        );
        assert_eq!(c.position(&dma), Ok(((i + 1) % 4) * 16));
    }
    s.run(c.stop_audio(&s, &mut dma)).unwrap();
    assert!(!dma.active());
    s.with_device(|m, _| {
        assert_eq!(m.get(r::AUDIO_ENABLE), 0);
        assert_eq!(m.get(r::INFO_SEND), 4);
        assert_eq!(m.get(r::AUDIO_CONTROL) & (1 << 30), 0);
    });
    c.stop_video(&s).unwrap();
    clean(&s, &mut c);
}
#[test]
fn tone_and_multichannel_pcm_have_distinct_mapping() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let fmt = Audio {
        channels: 8,
        allocation: 0x13,
        rate: Sampling::Hz176400,
        format: Format::Word24,
    };
    c.start_tone(fmt).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(r::MAUD_MASTER), 176_400);
        assert_eq!(m.get(r::AUDIO_BIST), 0xf1);
        assert_eq!(m.get(r::AUDIO_BIST_STATUS.at(1, 4)), 11);
        assert_eq!(m.get(r::AUDIO_PACKET), 0x1300_1b17);
    });
    s.run(c.stop_tone(&s)).unwrap();
    let mut dma = Model::default();
    let mut p = playback();
    p.audio = fmt;
    s.run(c.start_audio(&s, &mut dma, p)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.get(r::AUDIO_BIST) & 1, 0);
        assert_eq!((m.get(r::AUDIO_CONTROL) >> 18) & 7, 7);
        assert_eq!((m.get(r::AUDIO_CONTROL) >> 16) & 3, 0);
        assert_eq!(m.get(r::AUDIO_STATUS_WORD), 11);
    });
    s.run(c.stop_audio(&s, &mut dma)).unwrap();
    clean(&s, &mut c);
}
#[test]
fn dma_refusal_and_stop_retry_preserve_memory_ownership() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let mut dma = Model::default();
    let mut bad = playback();
    bad.ring.period = 256;
    s.clear_trace();
    assert_eq!(
        s.run(c.start_audio(&s, &mut dma, bad)),
        Err(Invalid::Buffer.into())
    );
    assert_eq!(s.trace().len(), 0);
    dma.inject(Kind::Device);
    assert_eq!(
        s.run(c.start_audio(&s, &mut dma, playback())),
        Err(Fault::Dma(Kind::Device).into())
    );
    assert_eq!(c.audio_state(), AudioState::Idle);
    s.run(c.start_audio(&s, &mut dma, playback())).unwrap();
    dma.inject(Kind::Timeout);
    assert_eq!(
        s.run(c.stop_audio(&s, &mut dma)),
        Err(Fault::Dma(Kind::Timeout).into())
    );
    assert!(dma.active());
    assert_eq!(c.audio_state(), AudioState::Stopping);
    assert_eq!(c.stop_video(&s), Err(Invalid::State.into()));
    s.run(c.stop_audio(&s, &mut dma)).unwrap();
    assert!(!dma.active());
    clean(&s, &mut c);
}
#[test]
fn cancellation_and_removal_do_not_forget_the_dma_channel() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let mut dma = Model::default();
    dma.set_latency(ms(1));
    assert!(
        s.run_within(us(10), c.start_audio(&s, &mut dma, playback()))
            .is_none()
    );
    assert_eq!(c.audio_state(), AudioState::Starting);
    s.run(c.stop_audio(&s, &mut dma)).unwrap();
    s.run(c.start_audio(&s, &mut dma, playback())).unwrap();
    assert!(s.run_within(us(10), c.stop_audio(&s, &mut dma)).is_none());
    assert!(dma.active());
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.stop_audio(&s, &mut dma)), Err(Error::Gone));
    assert!(!dma.active());
    s.run(c.release_removed(&s, &mut resources(&s))).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[derive(Default)]
struct Secure(Vec<(usize, u32)>);
impl Monitor for Secure {
    fn read(&mut self, off: usize) -> Option<u32> {
        self.0.iter().rev().find(|(o, _)| *o == off).map(|v| v.1)
    }
    fn write(&mut self, off: usize, v: u32) -> bool {
        self.0.push((off, v));
        true
    }
}
#[test]
fn security_owner_controls_cipher_and_crc() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let mut monitor = Secure::default();
    assert_eq!(c.enable_crc(&mut monitor, true), Err(Fault::Monitor.into()));
    monitor.0.extend([
        (0x58e0, 0x100),
        (0x550c, 0x20),
        (0x5500, 3),
        (0x5504, 4),
        (0x5508, 5),
    ]);
    c.enable_crc(&mut monitor, true).unwrap();
    assert_eq!(monitor.read(0x58e0), Some(0x111));
    assert_eq!(c.crc(&mut monitor), Ok([3, 4, 5]));
    c.reset_crc(&mut monitor).unwrap();
    c.enable_crc(&mut monitor, false).unwrap();
    c.begin_cipher(Cipher::Hdcp13).unwrap();
    assert_eq!(c.aksv(), Err(Fault::Key.into()));
    s.with_device(|m, _| {
        m.set(r::KEY_VALID, 1);
        m.set(r::HDCP13_STATUS, 1);
        m.set(r::AKSV, 0x0f0f_0f0f);
        m.set(r::AKSV.at(1, 4), 15);
        m.set(r::AN, 0x0403_0201);
        m.set(r::AN.at(1, 4), 0x0807_0605);
        m.set(r::R0, 0xbaad);
    });
    assert_eq!(c.aksv(), Ok([15; 5]));
    assert_eq!(c.nonce(), Ok([1, 2, 3, 4, 5, 6, 7, 8]));
    assert_eq!(c.receiver([0; 5], true), Err(Invalid::Selector.into()));
    c.receiver([0xf0; 5], true).unwrap();
    assert_eq!(c.response(), Ok(0xbaad));
    c.encrypt(true).unwrap();
    assert_eq!(c.stop_video(&s), Err(Invalid::State.into()));
    c.end_cipher().unwrap();
    c.begin_cipher(Cipher::Hdcp22).unwrap();
    c.encrypt(true).unwrap();
    s.with_device(|m, _| assert_eq!(m.get(r::HDCP22_CONTROL) & 1, 1));
    c.end_cipher().unwrap();
    clean(&s, &mut c);
}

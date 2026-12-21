//! Asynchronous audio requests, actual PL330 bursts, service interrupts
//! and resume after retraining a live stream.
mod common;
use common::{S, clean, mode, playback, stream, world};
use dma_model::Model as Channel;
use exynos_dp::{Action, Audio, Error, FifoStatus, Format, Invalid, Sampling, regs as r};
use exynos_dp_model::resources;
use hw::{BusAddr, DmaBuffer, Segment, time::tick_duration};
use pl330_model::{ModelConfig, Pl330Model, windows};
use proptest::prelude::*;
use sim::Sim;

fn requests(s: &S) -> u32 {
    s.with_device(|m, cx| m.audio_requests(cx))
}
fn deliver(s: &S, port: BusAddr, data: &[u8]) -> Option<usize> {
    s.with_device(|m, cx| m.audio_write(cx, port, data))
}
fn attach(s: &S, port: BusAddr, words: u8) {
    s.with_device(|m, _| {
        assert!(!m.connect_audio(port, 0));
        assert!(!m.connect_audio(port, 128));
        assert!(!m.connect_audio(port.offset(1), words));
        assert!(m.connect_audio(port, words));
    });
}

#[test]
fn arming_a_cyclic_dma_engine_and_restarting_after_link_loss() {
    const LINE: u8 = 3;
    let (s, mut c) = world();
    stream(&s, &mut c);
    let mut p = playback();
    attach(&s, p.fifo, 16);
    let dma = Sim::new(
        Pl330Model::new(ModelConfig::default()),
        BusAddr(0x3_0000_0000),
    );
    let (m, ext) = windows(dma.mmio());
    let cfg = pl330::Config {
        channels: 1,
        quirks: pl330::Quirks::SAMSUNG,
        ..pl330::Config::new(512)
    };
    let mut engine = pl330::Controller::new(m, Some(ext), dma.alloc(512, 64), cfg).unwrap();
    dma.run(engine.start(&dma)).unwrap();
    let token = engine.allocate(Some(LINE)).unwrap();
    let mut data = dma.alloc(256, 64);
    p.ring.buffer = Segment::new(data.bus_addr(), 256);
    dma.with_device(|m, _| m.connect(LINE, p.peripheral().unwrap(), &[]));
    let mut expected = Vec::new();
    let mut stale = None;
    for tag in [0x24, 0x81] {
        let old = c.irq_handle();
        if let Some(snapshot) = stale {
            assert_eq!(c.on_irq(snapshot), Err(Invalid::State.into()));
        }
        let mut ring = (0u8..=255).map(|b| b ^ tag).collect::<Vec<_>>();
        data.write_bytes(0, &ring);
        data.sync_for_device(0, 256);
        dma.run(c.start_audio(&dma, &mut engine.channel(token).unwrap(), p))
            .unwrap();
        assert!(c.audio_fifo().unwrap().request);
        let irq = engine.irq_handle().unwrap();
        let start = s.now();
        for n in 0..9u32 {
            let count = requests(&s);
            assert_eq!(count, 16);
            dma.with_device(|m, _| m.request(LINE, count));
            let event = irq.take_irq().unwrap();
            assert_eq!(engine.on_irq(&dma, event).unwrap().periods, 1);
            let channel = engine.channel(token).unwrap();
            let done = c.completed(&channel).unwrap();
            let off = (n % 4) as usize * 64;
            assert_eq!(done, Segment::new(data.bus_addr().offset(off as u64), 64));
            let bytes = &mut ring[off..off + 64];
            dma.with_device(|m, _| {
                let out = m.output(LINE);
                assert_eq!(&out[expected.len()..], bytes);
                assert_eq!(deliver(&s, p.fifo, &out[expected.len()..]), Some(64));
            });
            expected.extend_from_slice(bytes);
            bytes.fill(u8::try_from(n).unwrap());
            data.write_bytes(off, bytes);
            data.sync_for_device(off, 64);
            assert_eq!(
                c.audio_fifo().unwrap(),
                FifoStatus {
                    level: 16,
                    request: false,
                    acknowledge: true
                }
            );
            s.advance_to(start + tick_duration(16 * (n + 1), 48_000).unwrap());
            assert_eq!(
                c.audio_fifo().unwrap(),
                FifoStatus {
                    level: 0,
                    request: true,
                    acknowledge: false
                }
            );
            assert!(!s.irq_asserted());
        }
        s.with_device(|m, _| assert_eq!(m.audio_output(), expected));
        if stale.is_none() {
            s.with_device(|m, _| m.sink_mut().status([0; 6]));
            assert_eq!(s.run(c.service(&s)).unwrap().action, Action::Retrain);
            assert_eq!(
                s.run(c.train(&s, &mut resources(&s))),
                Err(Invalid::State.into())
            );
            let snapshot = old.take_irq().unwrap();
            assert_eq!(snapshot.events.audio, r::AudioIrq::UNDER.mask());
            assert!(c.on_irq(snapshot).unwrap().audio_error);
            stale = Some(snapshot);
        }
        dma.run(c.stop_audio(&dma, &mut engine.channel(token).unwrap()))
            .unwrap();
        assert_eq!(requests(&s), 0);
        c.stop_video(&s).unwrap();
        if tag == 0x24 {
            s.run(c.probe(&s)).unwrap();
            s.run(c.train(&s, &mut resources(&s))).unwrap();
            s.run(c.video(&s, mode(), None)).unwrap();
        }
    }
    engine.release(token).unwrap();
    dma.run(engine.stop(&dma)).unwrap();
    dma.with_device(|m, _| assert!(m.violations().is_empty(), "{:?}", m.violations()));
    clean(&s, &mut c);
}

#[test]
fn complete_multichannel_frames_and_error_rearming() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let mut p = playback();
    p.audio = Audio {
        channels: 8,
        format: Format::Word24,
        rate: Sampling::Hz44100,
        allocation: 0x13,
    };
    attach(&s, p.fifo, 17);
    let mut channel = Channel::default();
    let data = [7; 96];
    assert_eq!(c.audio_fifo(), Err(Invalid::State.into()));
    assert_eq!(deliver(&s, p.fifo, &data), None);
    s.run(c.start_audio(&s, &mut channel, p)).unwrap();
    let start = s.now();
    let irq = c.irq_handle();
    assert_eq!(requests(&s), 2);
    assert_eq!(deliver(&s, p.fifo.offset(4), &data), None);
    assert_eq!(deliver(&s, p.fifo, &data[..31]), None);
    assert_eq!(deliver(&s, p.fifo, &data), Some(64));
    assert_eq!(requests(&s), 0);
    s.with_device(|m, _| assert!(!m.connect_audio(p.fifo, 64)));
    let event = irq.take_irq().unwrap();
    assert_eq!(event.events.audio, r::AudioIrq::OVER.mask());
    assert!(c.on_irq(event).unwrap().audio_error);
    assert!(!s.irq_asserted());
    s.advance_to(start + tick_duration(1, 44_100).unwrap());
    assert_eq!(requests(&s), 1);
    assert_eq!(c.audio_fifo().unwrap().level, 8);
    s.advance_to(start + tick_duration(2, 44_100).unwrap());
    assert!(!s.irq_asserted());
    for n in 3..8 {
        s.advance_to(start + tick_duration(n, 44_100).unwrap());
        assert!(s.irq_asserted());
        let event = irq.take_irq().unwrap();
        assert_eq!(event.events.audio, r::AudioIrq::UNDER.mask());
        assert!(c.on_irq(event).unwrap().audio_error);
        assert!(!s.irq_asserted());
    }
    assert_eq!(deliver(&s, p.fifo, &data[..32]), Some(32));
    s.run(c.stop_audio(&s, &mut channel)).unwrap();
    s.with_device(|m, _| assert_eq!(m.audio_output(), data));
    assert_eq!(requests(&s), 0);
    assert!(!s.irq_asserted());
    clean(&s, &mut c);
}

#[test]
fn removed_fifo_does_not_accept_new_samples() {
    let (s, mut c) = world();
    stream(&s, &mut c);
    let p = playback();
    attach(&s, p.fifo, 12);
    let mut channel = Channel::default();
    s.run(c.start_audio(&s, &mut channel, p)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.audio_fifo(), Err(Error::Gone));
    assert_eq!(requests(&s), 0);
    assert_eq!(deliver(&s, p.fifo, &[1; 4]), None);
    assert_eq!(s.run(c.stop_audio(&s, &mut channel)), Err(Error::Gone));
    assert!(!channel.active());
    s.run(c.release_removed(&s, &mut resources(&s))).unwrap();
}
proptest! {
    #[test]
    fn independent_fifo_reads(buffer in any::<u32>(),latency in any::<u32>()){
        let status=FifoStatus::decode(r::Buffer(buffer),r::Latency(latency));
        prop_assert_eq!(u32::from(status.level),(buffer>>5)&127);
        prop_assert_eq!(status.request,(latency>>18)&1!=0);
        prop_assert_eq!(status.acknowledge,(latency>>21)&1!=0);
    }
}

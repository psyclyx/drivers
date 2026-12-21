//! Execute generated instructions against the simulated DMA bus.
mod common;
use common::*;
use dma::{Channel, Direction, Transfer};
use hw::{BusAddr, DmaBuffer, Segment};
use pl330::{Binding, Config, Controller, Invalid, Phase, Quirks, Thread, Unsupported};
use pl330_model::{DATA, INSTRUCTION, ModelConfig, Pl330Model};
use sim::{DMA_BASE, Sim};

#[test]
fn playback_wraps_and_reports_periods() {
    let (s, mut c) = world();
    let t = bring_up(&s, &mut c);
    s.with_device(|m, _| m.connect(LINE, FIFO, &[]));
    let (_buffer, ring, input) = cyclic(&s);
    {
        let mut port = c.channel(t).unwrap();
        s.run(port.start_cyclic(&s, Direction::ToDevice, FIFO, ring))
            .unwrap();
        assert_eq!(port.position(), Ok(ring.buffer.addr));
    }
    assert_eq!(c.status(t), Ok(Thread::WaitPeripheral));
    assert_eq!(
        s.run(c.submit(&s, t, transfer(ring))),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.release(t), Err(Invalid::Busy.into()));
    assert_eq!(c.suspend(&s), Err(Invalid::Busy.into()));
    s.with_device(|m, _| {
        assert_eq!(m.reg(INSTRUCTION), 11);
        assert_eq!(m.reg(DATA), 11);
        assert_eq!(m.reg(DATA + 4), 3);
    });
    let irq = c.irq_handle().unwrap();
    for i in 0..6 {
        s.with_device(|m, _| m.request(LINE, 4));
        let work = irq.take_irq().unwrap();
        assert_eq!(work.events, 1);
        assert_eq!(c.on_irq(&s, work).unwrap().periods, 1);
        assert!(!irq.take_irq().unwrap().pending());
        let pos = c.position(t).unwrap();
        assert_eq!(
            ring.completed(pos).unwrap().addr,
            ring.buffer.addr.offset((i % 4) * 64)
        );
    }
    assert_eq!(c.phase(t), Ok(Phase::Running));
    s.run(c.channel(t).unwrap().stop(&s)).unwrap();
    c.release(t).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.output(LINE), [&input[..], &input[..128]].concat());
        assert_eq!(m.reg(0x20), 0);
    });
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}
#[test]
fn receive_scatter_handles_short_final_bursts() {
    for quirks in [
        Quirks::NONE,
        Quirks::SAMSUNG,
        Quirks::NO_FLUSHP | Quirks::PERIPH_BURST,
    ] {
        let (s, mut c) = world_with(Config { quirks, ..config() }, ModelConfig::default());
        let t = bring_up(&s, &mut c);
        let first = s.alloc(20, 64);
        let second = s.alloc(12, 64);
        let dst = [
            Segment::new(first.bus_addr(), 20),
            Segment::new(second.bus_addr(), 12),
        ];
        let data = (0u8..32).collect::<Vec<_>>();
        s.with_device(|m, _| {
            m.connect(LINE, FIFO, &data);
            m.request(LINE, 3);
        });
        let xfer = Transfer::Scatter {
            direction: Direction::FromDevice,
            peripheral: FIFO,
            segments: &dst,
        };
        s.run(c.submit(&s, t, xfer)).unwrap();
        assert_eq!(s.run(c.wait(&s, t)).unwrap().completed, 1);
        assert_eq!(c.phase(t), Ok(Phase::Complete));
        s.run(c.stop_channel(&s, t)).unwrap();
        first.sync_for_cpu(0, 20);
        second.sync_for_cpu(0, 12);
        let mut bytes = [0; 32];
        first.read_bytes(0, &mut bytes[..20]);
        second.read_bytes(0, &mut bytes[20..]);
        assert_eq!(bytes, data.as_slice());
        s.run(c.stop(&s)).unwrap();
        clean(&s);
    }
}
#[test]
fn parallel_channels_and_polling_preserve_unrelated_events() {
    let (s, mut c) = world();
    let t = bring_up(&s, &mut c);
    let b = c
        .reserve(Binding {
            channel: 1,
            event: 31,
            request: None,
        })
        .unwrap();
    assert_eq!(c.allocate(None), Err(Invalid::Busy.into()));
    let (_playback, ring, input) = cyclic(&s);
    let dst = s.alloc(256, 64);
    s.with_device(|m, _| m.connect(LINE, FIFO, &[]));
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    s.run(c.submit(
        &s,
        b,
        Transfer::Copy {
            source: ring.buffer,
            destination: dst.bus_addr(),
        },
    ))
    .unwrap();
    s.with_device(|m, _| m.request(LINE, 8));
    assert_eq!(s.run(c.wait(&s, t)).unwrap().periods, 1);
    let irq = c.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(irq.events, 1 << 31);
    assert_eq!(c.on_irq(&s, irq).unwrap().completed, 2);
    assert_eq!(c.position(t).unwrap(), ring.buffer.addr.offset(128));
    s.run(c.stop_channel(&s, b)).unwrap();
    let mut output = [0; 256];
    dst.sync_for_cpu(0, 256);
    dst.read_bytes(0, &mut output);
    assert_eq!(&output[..], input.as_slice());
    c.release(b).unwrap();
    let replacement = c.allocate(None).unwrap();
    assert_eq!(replacement.binding().channel, 1);
    assert_eq!(c.phase(b), Err(Invalid::Channel.into()));
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}
#[test]
fn legacy_32_bit_copy_and_barriers() {
    let model = ModelConfig {
        id: hw::AmbaId(0x0004_1330),
        ..ModelConfig::default()
    };
    let s = Sim::new(Pl330Model::new(model), DMA_BASE);
    let mut c = Controller::new(s.mmio(), None, s.alloc(1024, 64), config()).unwrap();
    s.run(c.start(&s)).unwrap();
    let t = c.allocate(None).unwrap();
    let len = 8225;
    let mut source = s.alloc(len, 64);
    let dst = s.alloc(len, 64);
    let input = (0u8..=255).cycle().take(len).collect::<Vec<_>>();
    source.write_bytes(0, &input);
    source.sync_for_device(0, len);
    s.run(c.submit(
        &s,
        t,
        Transfer::Copy {
            source: Segment::new(source.bus_addr(), len as u32),
            destination: dst.bus_addr(),
        },
    ))
    .unwrap();
    let mut encoded = vec![0; c.program(t).unwrap().unwrap().bytes];
    c.buffer().read_bytes(0, &mut encoded);
    assert!(encoded.windows(4).any(|b| b == [4, 0x12, 8, 0x13]));
    s.run(c.wait(&s, t)).unwrap();
    s.run(c.stop_channel(&s, t)).unwrap();
    let mut output = vec![0; len];
    dst.sync_for_cpu(0, len);
    dst.read_bytes(0, &mut output);
    assert_eq!(output, input);
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}
#[test]
fn long_cyclic_period_and_capacity_rejection() {
    let (s, mut c) = world();
    let t = bring_up(&s, &mut c);
    let mut src = s.alloc(8192, 64);
    let input = (0u8..=255).cycle().take(8192).collect::<Vec<_>>();
    src.write_bytes(0, &input);
    src.sync_for_device(0, input.len());
    let ring = dma::Cyclic {
        buffer: Segment::new(src.bus_addr(), 8192),
        period: 4096,
    };
    s.with_device(|m, _| {
        m.connect(LINE, FIFO, &[]);
        m.request(LINE, 256);
    });
    s.run(c.submit(&s, t, transfer(ring))).unwrap();
    assert_eq!(s.run(c.wait(&s, t)).unwrap().periods, 1);
    s.with_device(|m, _| assert_eq!(m.output(LINE), &input[..4096]));
    s.run(c.stop_channel(&s, t)).unwrap();
    let too_many = [Segment::new(src.bus_addr(), 4); 64];
    let xfer = Transfer::Scatter {
        direction: Direction::ToDevice,
        peripheral: FIFO,
        segments: &too_many,
    };
    assert_eq!(
        s.run(c.submit(&s, t, xfer)),
        Err(Unsupported::Capacity.into())
    );
    assert_eq!(c.phase(t), Ok(Phase::Idle));
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}
#[test]
fn extension_alias_and_alignment_errors() {
    let (s, mut c) = world();
    let t = bring_up(&s, &mut c);
    let copy = |addr| Transfer::Copy {
        source: Segment::new(BusAddr(addr), 128),
        destination: BASE.offset(0x10000),
    };
    assert_eq!(
        s.run(c.submit(&s, t, copy(BASE.0))),
        Err(Invalid::Alias.into())
    );
    assert_eq!(
        s.run(c.submit(&s, t, copy(0xffff_fff0))),
        Err(Unsupported::Window.into())
    );
    assert_eq!(
        s.run(c.submit(&s, t, copy(1 << 36))),
        Err(Invalid::Address.into())
    );
    assert_eq!(c.phase(t), Ok(Phase::Idle));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn late_completion_does_not_finish_a_second_program_on_the_same_lease() {
    let (s, mut c) = world();
    s.run(c.start(&s)).unwrap();
    let token = c.allocate(None).unwrap();
    let (_source, ring, _) = cyclic(&s);
    let dest = s.alloc(256, 64);
    let copy = Transfer::Copy {
        source: ring.buffer,
        destination: dest.bus_addr(),
    };
    assert!(matches!(
        c.channel_irq(token),
        Err(pl330::Error::Invalid(Invalid::State))
    ));
    s.run(c.submit(&s, token, copy)).unwrap();
    s.advance(hw::time::us(50));
    let irq = c.channel_irq(token).unwrap().take_irq().unwrap();
    assert_eq!(irq.events, 1);
    s.run(c.stop_channel(&s, token)).unwrap();
    s.run(c.submit(&s, token, copy)).unwrap();
    assert_eq!(c.on_irq(&s, irq), Err(Invalid::Stale.into()));
    assert_eq!(c.phase(token), Ok(Phase::Running));
    assert_eq!(s.run(c.wait(&s, token)).unwrap().completed, 1);
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}

#[test]
fn per_channel_snapshot_leaves_siblings_pending_and_shared_power_epoch_expires() {
    let (s, mut c) = world();
    let token = bring_up(&s, &mut c);
    let sibling = c
        .reserve(Binding {
            channel: 1,
            event: 31,
            request: None,
        })
        .unwrap();
    let (_playback, ring, _) = cyclic(&s);
    let dst = s.alloc(256, 64);
    s.with_device(|m, _| m.connect(LINE, FIFO, &[]));
    s.run(c.submit(&s, token, transfer(ring))).unwrap();
    s.run(c.submit(
        &s,
        sibling,
        Transfer::Copy {
            source: ring.buffer,
            destination: dst.bus_addr(),
        },
    ))
    .unwrap();
    s.with_device(|m, _| m.request(LINE, 4));
    s.advance(hw::time::us(50));
    let irq = c.channel_irq(token).unwrap().take_irq().unwrap();
    assert_eq!(irq.events, 1);
    assert_eq!(c.on_irq(&s, irq).unwrap().periods, 1);
    let old = c.irq_handle().unwrap().take_irq().unwrap();
    assert_eq!(old.events, 1 << 31);
    for lease in [token, sibling] {
        s.run(c.stop_channel(&s, lease)).unwrap();
    }
    c.suspend(&s).unwrap();
    s.run(c.resume(&s)).unwrap();
    assert_eq!(c.on_irq(&s, old), Err(Invalid::Stale.into()));
    assert_eq!(c.phase(sibling), Ok(Phase::Idle));
    s.run(c.stop(&s)).unwrap();
    clean(&s);
}

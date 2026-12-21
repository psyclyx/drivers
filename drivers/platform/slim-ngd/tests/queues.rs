//! NGD over a real remote BAM pair with both receive formats.
mod common;
use common::*;
use hw::{DmaBuffer, time::ms};
use slim_ngd::{
    Error, Fault, Invalid, Pipes, Receiver, Resume, Suspend, Unsupported, Wait, queue::Write,
};
use slim_ngd_model::{Fault as Inject, ModelConfig, Service};
use slimbus::{
    Access, Bus, Client, Disconnect, Flow, Format, Manager, Route, Schedule, Space, Stream,
};

const MODES: [Option<Receiver>; 3] = [Some(Receiver::Words), Some(Receiver::Messages), None];

#[test]
fn assigned_system_pipes_and_wrapping_transfers() {
    for mode in MODES {
        let s = world_dma(ModelConfig::default());
        let mut service = Service::default();
        let mut slots = Slots::new();
        let mut host = slots.host(&s, mode);
        s.run_within(ms(5), host.start(&mut service, &s))
            .unwrap()
            .unwrap();
        assert_eq!(s.run(host.resolve(&s, EA)), Ok(Some(la())));
        let dst = Client(la());
        let mut out = [0; 16];
        for n in 0u8..14 {
            let data = [n; 16];
            let exchange = Access::exchange(Space::Value, 0x823, &data, &mut out).unwrap();
            s.run(host.transfer(&s, la(), exchange)).unwrap();
            assert_eq!(out, [n.saturating_sub(1); 16]);
        }
        let mut buf = [0; 45];
        s.run(dst.write_bytes(&mut host, &s, Space::Value, 0x870, &[0xff; 45]))
            .unwrap();
        s.run(dst.read_bytes(&mut host, &s, Space::Value, 0x870, &mut buf))
            .unwrap();
        assert_eq!(buf, [0xff; 45]);
        s.run(host.stop(&mut service, &s)).unwrap();
        let (_, queues, _power) = host.into_parts();
        let (engine, tx, rx) = queues.into_buffers();
        assert_eq!(tx.len(), 128);
        assert_eq!(rx.is_some(), mode.is_some());
        assert_eq!(engine.state(), qcom_bam::State::Stopped);
        s.with_device(|m, _| {
            assert!(m.bam.processed > 20);
            assert!(!m.bam.target.running());
        });
    }
}
#[test]
fn one_descriptor_for_single_destination_bulk() {
    let s = world_dma(ModelConfig::default());
    let mut service = Service::default();
    let mut slots = Slots::new();
    let mut host = slots.host(&s, Some(Receiver::Words));
    s.run(host.start(&mut service, &s)).unwrap();
    let before = s.with_device(|m, _| m.bam.processed);
    let write = Write {
        offset: 0x1a,
        data: &[1, 2, 3, 4, 5, 6],
        repeat: false,
    };
    let invalid = Write {
        offset: 0xc00,
        ..write
    };
    assert_eq!(
        s.run(host.bulk(&s, la(), &[write, invalid])),
        Err(Invalid::Message.into())
    );
    assert_eq!(
        s.run(host.bulk(&s, la(), &[write; 14])),
        Err(Invalid::Buffer.into())
    );
    let fifo = Write {
        offset: 0x40,
        repeat: true,
        ..write
    };
    s.run(host.bulk(&s, la(), &[write, fifo])).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.bam.processed, before + 1);
        let dev = m.bam.target.bus.device(la()).unwrap();
        assert_eq!(dev.values[&0x1f], 6);
        assert_eq!(dev.values[&0x40], 6);
        assert_eq!(m.bam.target.repeated.len(), 1);
    });
    s.run(host.stop(&mut service, &s)).unwrap();
}
#[test]
fn hot_and_cold_resume_while_dsp_owns_the_bus() {
    for mode in MODES {
        let s = world_dma(ModelConfig::default());
        let mut service = Service::default();
        let mut slots = Slots::new();
        let mut host = slots.host(&s, mode);
        s.run(host.start(&mut service, &s)).unwrap();
        for retained in [true, false] {
            s.run(host.suspend(&mut service, &s, Suspend::Deferred))
                .unwrap();
            if !retained {
                s.with_device(|m, _| m.bam.target.reset());
            }
            let result = s.run(host.resume(&mut service, &s)).unwrap();
            assert_eq!(
                result,
                if retained {
                    Resume::Retained
                } else {
                    Resume::Reinitialized
                }
            );
            let schedule =
                Schedule::new(host.framer(), Flow::Sink, Format::pcm(44_100, 16)).unwrap();
            let routes = [
                Route {
                    port: 3,
                    channel: 0xc0,
                },
                Route {
                    port: 5,
                    channel: 0xc1,
                },
            ];
            let mut stream = Stream::<2>::new(la(), schedule, &routes, Disconnect::First).unwrap();
            s.run(stream.start(&mut host, &s)).unwrap();
            s.with_device(|m, _| assert_eq!(m.bam.target.bus.used(), 120));
            s.run(stream.stop(&mut host, &s)).unwrap();
        }
        s.run(host.stop(&mut service, &s)).unwrap();
    }
}
#[test]
fn producer_requires_complete_word_and_tx_can_stall() {
    let s = world_dma(ModelConfig::default());
    let mut service = Service::default();
    let mut slots = Slots::new();
    let mut host = slots.host(&s, Some(Receiver::Words));
    s.run(host.start(&mut service, &s)).unwrap();
    s.with_device(|m, _| m.bam.target.inject(Inject::Truncate));
    assert_eq!(s.run(host.resolve(&s, EA)), Err(Fault::Completion.into()));
    s.run(host.stop(&mut service, &s)).unwrap();
    s.run(host.start(&mut service, &s)).unwrap();
    s.with_device(|m, _| m.bam.inject(qcom_bam_model::Fault::Stall(3)));
    let result = s.run_within(ms(4), host.resolve(&s, EA)).unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Transmit,
            ..
        })
    ));
    assert!(host.pending());
    s.run(host.stop(&mut service, &s)).unwrap();
}
#[test]
fn unsupported_or_mismatched_queues_do_not_touch_payloads() {
    for pipes in [None, Some(Pipes { rx: 4, tx: 5 })] {
        let s = world_dma(ModelConfig {
            pipes,
            ..ModelConfig::default()
        });
        let mut service = Service::default();
        let mut slots = Slots::new();
        let mut host = slots.host(&s, Some(Receiver::Messages));
        let err = s.run(host.start(&mut service, &s)).unwrap_err();
        assert_eq!(
            err,
            if pipes.is_some() {
                Invalid::Pipes.into()
            } else {
                Unsupported::Queues.into()
            }
        );
        s.with_device(|m, _| assert_eq!(m.bam.processed, 0));
        s.run(host.stop(&mut service, &s)).unwrap();
    }
}

#[test]
fn early_producer_eot_does_not_consume_following_message() {
    let s = world_dma(ModelConfig::default());
    let mut service = Service::default();
    let mut slots = Slots::new();
    let mut host = slots.host(&s, Some(Receiver::Words));
    s.run(host.start(&mut service, &s)).unwrap();
    s.with_device(|m, _| m.bam.target.raw(&[0x1f, 0x29, 0, 1]));
    assert_eq!(host.poll(&s), Err(Fault::Frame.into()));
    assert_eq!(s.run(host.resolve(&s, EA)), Ok(Some(la())));
    s.run(host.stop(&mut service, &s)).unwrap();
}

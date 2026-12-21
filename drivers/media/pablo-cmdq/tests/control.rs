//! Direct, DMA and fast-readout execution, failure and recovery.
mod common;
use common::*;
use hw::{BusAddr, DmaBuffer, Reg, time::us};
use pablo_cmdq::{
    Controller, Error, Fault, Frame, Invalid, Irq, Masks, State, Unsupported, Wait, Write,
    regs as r, wire::Addressing,
};
use pablo_cmdq_model::{Fault as Inject, Model, ModelConfig};
use sim::Sim;

#[test]
fn direct_and_dma_apply_identical_images() {
    let s = world();
    let mut c = bring_up(&s);
    let frame = Frame::single(123);
    c.submit(&s, frame, IMAGE).unwrap();
    assert_eq!(c.pending(), Some(frame));
    assert_eq!(c.submit(&s, frame, IMAGE), Err(Invalid::Busy.into()));
    let done = s.run(c.wait(&s)).unwrap();
    assert_eq!(done.frame, frame);
    assert_eq!(
        done.events.pipeline,
        r::FRAME_END | r::FRAME_START | r::SETTING_DONE
    );
    assert_eq!(c.pending(), None);
    let expected = s.with_device(|m, _| m.engine().writes.clone());
    assert_eq!(expected.len(), 26);
    assert_eq!(expected[2], (Reg::new(0x1300), 1));
    assert_eq!(&expected[23..], &[(FIFO, 21), (FIFO, 22), (FIFO, 23)]);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert!(c.into_buffer().is_none());

    for (addressing, base) in [
        (Addressing::Bits32, 0x9000_0000),
        (Addressing::Bits36, 0x8_1234_5670),
    ] {
        let model = ModelConfig {
            addressing,
            register_base: 0x8200_0000,
            loader_gate: Some(Reg::new(0x1600)),
            ..ModelConfig::default()
        };
        let s = Sim::new(Model::new(model), BusAddr(base));
        let mut cfg = cfg();
        cfg.addressing = Some(addressing);
        cfg.loader_gate = model.loader_gate;
        let mut c =
            Controller::with_loader(s.mmio(), arena(&s, 320), model.register_base, cfg).unwrap();
        assert_eq!(c.layout().unwrap().capacity(), 4);
        s.run(c.start(&s)).unwrap();
        c.submit(&s, frame, IMAGE).unwrap();
        let dma = s.run(c.wait(&s)).unwrap();
        assert_eq!(dma.events.pipeline, done.events.pipeline | r::C_LOADER_END);
        s.with_device(|m, _| {
            assert_eq!(m.done()[0].headers, 4);
            assert_eq!(&m.engine().writes[1..], &expected);
        });
        s.run(c.stop(&s)).unwrap();
        let d = c.into_buffer().unwrap();
        assert_eq!(d.read_u32_le(0), 0x9007b);
        assert_eq!(d.read_u32_le(12), 0x55);
        assert_eq!(d.read_u32_le(28), 0x5555_5555);
        assert_eq!(d.read_u32_le(44), 0x155);
        assert_eq!(d.read_u32_le(48), 0xb007b);
        assert_eq!(d.read_u32_le(64), 0x8200_2110);
        assert_eq!(d.read_u32_le(64 + 12), 0x18);
        assert_eq!(d.read_u32_le(64 + 16), 0);
    }
}

#[test]
fn sixteen_entries_share_a_single_image_and_completion() {
    let s = world();
    let mut c = Controller::with_loader(s.mmio(), arena(&s, 320), 0, cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    let mut f = Frame::single(0xffff);
    f.count = 16;
    c.submit(&s, f, IMAGE).unwrap();
    assert_eq!(s.run(c.wait(&s)).unwrap().frame, f);
    s.with_device(|m, _| {
        for (i, shot) in m.done().iter().enumerate() {
            assert_eq!(shot.index as usize, i);
            assert_eq!(
                shot.groups,
                match i {
                    0 => 1,
                    15 => 2,
                    _ => 0,
                }
            );
        }
        assert_eq!(m.done().len(), 16);
        assert_eq!(m.word(r::CMDQ_FRAME_ID), u32::MAX);
        assert_eq!(m.word(r::CMDQ_QUEUE_0_INFO), 0);
        assert_eq!(m.word(r::CMDQ_FRAME_COUNTER), 16);
    });
}

#[test]
fn fifo_handoff_split_irq_and_stale_identity() {
    let s = world_with(ModelConfig {
        manual_input: true,
        ..ModelConfig::default()
    });
    let mut c = bring_up(&s);
    let irq = c.irq_handle();
    let mut f = Frame::single(23);
    f.paths.input = [true, false];
    f.paths.synchronize = true;
    c.submit(&s, f, IMAGE).unwrap();
    s.advance(us(80));
    assert!(irq.take_irq().unwrap().is_none());
    s.with_device(|m, _| m.input());
    s.tick();
    assert!(s.irq_asserted());
    let first = irq.clone().take_irq().unwrap().unwrap();
    assert_ne!(first.events.pipeline & r::FRAME_START, 0);
    assert!(c.on_irq(&s, first).unwrap().is_none());
    assert!(!s.irq_asserted());
    s.advance(us(60));
    let last = irq.take_irq().unwrap().unwrap();
    assert_eq!(last.events.pipeline, r::FRAME_END);
    assert_eq!(c.on_irq(&s, last).unwrap().unwrap().frame, f);
    assert_eq!(c.on_irq(&s, last), Err(Invalid::Identity.into()));
    c.submit(&s, Frame::single(33), IMAGE).unwrap();
    assert_eq!(c.on_irq(&s, last), Err(Fault::Frame(23).into()));
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn malformed_scripts_and_configurations_cannot_trigger_hardware() {
    let s = world();
    let mut bad = cfg();
    bad.enabled.pipeline = 0;
    assert_eq!(
        Controller::new(s.mmio(), bad).err(),
        Some(Invalid::Config.into())
    );
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    let frame = Frame::single(5);
    assert_eq!(c.submit(&s, frame, IMAGE), Err(Invalid::State.into()));
    assert_eq!(s.records().len(), 0);
    s.run(c.start(&s)).unwrap();
    let n = s.records().len();
    for item in [
        Write::One(r::CMDQ_ENABLE, 1),
        Write::One(Reg::new(0xb10), 1),
        Write::Repeat(Reg::new(0x2811), &[1]),
        Write::Consecutive(Reg::new(0x2fc), &[1, 2]),
        Write::Consecutive(Reg::new(0xfffc), &[1, 2]),
        Write::Repeat(FIFO, &[]),
    ] {
        assert!(c.submit(&s, frame, &[IMAGE[0], item][..]).is_err());
    }
    assert_eq!(c.submit(&s, frame, &[][..]), Err(Invalid::Empty.into()));
    assert_eq!(
        c.submit(&s, Frame { count: 17, ..frame }, IMAGE),
        Err(Invalid::Count.into())
    );
    assert_eq!(s.records().len(), n);
    assert_eq!(s.with_device(|m, _| m.word(LOCAL)), 0);
    s.run(c.stop(&s)).unwrap();
    let mut c = Controller::with_loader(s.mmio(), arena(&s, 319), 0, cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.submit(&s, frame, IMAGE), Err(Invalid::Space.into()));
    assert_eq!(c.pending(), None);
    c.submit(&s, frame, &IMAGE[..2]).unwrap();
    s.run(c.wait(&s)).unwrap();
}

#[test]
fn reset_faults_are_bounded_and_retryable() {
    for (fault, expected) in [(Inject::Locked, Wait::Locked), (Inject::Reset, Wait::Reset)] {
        let s = world();
        let mut c = Controller::new(s.mmio(), cfg()).unwrap();
        s.with_device(|m, _| m.inject(fault));
        assert!(
            matches!(s.run(c.start(&s)),Err(Error::Timeout{waiting_for,..}) if waiting_for==expected)
        );
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| m.inject(Inject::Recover));
        s.run(c.recover(&s)).unwrap();
        assert_eq!(c.state(), State::Running);
    }
}

#[test]
fn incompatible_revision_and_disappearing_registers() {
    let s = world_with(ModelConfig {
        version: 9,
        ..ModelConfig::default()
    });
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert_eq!(s.run(c.start(&s)), Err(Unsupported::Version(9).into()));
    assert_eq!(c.state(), State::Attached);
    s.run(c.stop(&s)).unwrap();
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.with_device(|m, _| m.inject(Inject::Discard(r::INT_REQ_INT1_ENABLE)));
    assert_eq!(
        s.run(c.start(&s)),
        Err(Fault::Readback(r::INT_REQ_INT1_ENABLE.offset).into())
    );
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.recover(&s)), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    let n = s.records().len();
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(s.records().len(), n);
}

#[test]
fn timeout_and_cancel_retain_images() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert_eq!(s.run_within(us(1), c.start(&s)), None);
    assert_eq!(c.state(), State::Resetting);
    s.run(c.recover(&s)).unwrap();
    let frame = Frame::single(34);
    s.with_device(|m, _| m.inject(Inject::Stall));
    c.submit(&s, frame, IMAGE).unwrap();
    assert_eq!(s.run_within(us(17), c.wait(&s)), None);
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert_eq!(c.pending(), Some(frame));
    s.with_device(|m, _| m.inject(Inject::Recover));
    assert_eq!(s.run(c.wait(&s)).unwrap().frame, frame);
    c.submit(&s, frame, IMAGE).unwrap();
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.pending(), None);
}

#[test]
fn errors_win_over_frame_end() {
    for mask in [
        Masks {
            pipeline: r::CMDQ_ERROR,
            ..Masks::default()
        },
        Masks {
            command: 8,
            ..Masks::default()
        },
        Masks {
            auxiliary: 1,
            ..Masks::default()
        },
    ] {
        let s = world();
        let mut c = bring_up(&s);
        s.with_device(|m, _| m.inject(Inject::Completion(mask)));
        let frame = Frame::single(0x99);
        c.submit(&s, frame, IMAGE).unwrap();
        assert!(
            matches!(s.run(c.wait(&s)),Err(Error::Device(Fault::Interrupt(v))) if v.intersection(mask)==mask && v.pipeline&r::FRAME_END!=0)
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.pending(), Some(frame));
        s.run(c.recover(&s)).unwrap();
        assert_eq!(c.pending(), None);
        c.submit(&s, frame, IMAGE).unwrap();
        s.run(c.wait(&s)).unwrap();
    }
}
#[test]
fn corrupted_loader_and_wrong_identity_never_retire() {
    let s = world();
    let mut c = Controller::with_loader(s.mmio(), arena(&s, 320), 0, cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    let frame = Frame::single(127);
    s.with_device(|m, _| m.inject(Inject::Loader));
    c.submit(&s, frame, IMAGE).unwrap();
    assert!(
        matches!(s.run(c.wait(&s)),Err(Error::Device(Fault::Interrupt(v))) if v.pipeline&r::C_LOADER_ERROR!=0)
    );
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| m.inject(Inject::Identity(50)));
    c.submit(&s, frame, IMAGE).unwrap();
    assert_eq!(s.run(c.wait(&s)), Err(Fault::Frame(50).into()));
    assert_eq!(c.pending(), Some(frame));
}

#[test]
fn unexpected_irq_bits_cannot_be_claimed() {
    let s = world();
    let mut c = bring_up(&s);
    let events = Masks {
        auxiliary: 8,
        ..Masks::default()
    };
    s.with_device(|m, _| m.inject(Inject::Interrupt(events)));
    assert!(c.irq_handle().take_irq().unwrap().is_none());
    assert_eq!(s.with_device(|m, _| m.word(r::INT_REQ_INT1)), 8);
    assert_eq!(
        c.on_irq(&s, Irq { frame: 0, events }),
        Err(Invalid::Identity.into())
    );
}

#[test]
fn protected_loader_channel_and_exact_image_capacity() {
    let s = world();
    let mut config = cfg();
    config.loader_gate = Some(Reg::new(0x1600));
    let mut c = Controller::with_loader(s.mmio(), arena(&s, 320), 0, config).unwrap();
    s.run(c.start(&s)).unwrap();
    let n = s.records().len();
    let frame = Frame::single(7);
    assert_eq!(pablo_cmdq::loader_bytes(IMAGE), Ok(320));
    let crossing = [Write::Consecutive(Reg::new(0x15fc), &[1, 2])];
    assert_eq!(
        c.submit(&s, frame, &crossing[..]),
        Err(Invalid::Register(0x1600).into())
    );
    let too_many = [Write::Repeat(FIFO, &[1; 65])];
    assert_eq!(
        c.submit(&s, frame, &too_many[..]),
        Err(Invalid::Space.into())
    );
    assert_eq!(s.records().len(), n);
    c.submit(&s, frame, IMAGE).unwrap();
    s.run(c.wait(&s)).unwrap();
}
#[test]
fn cancelled_stop_and_failed_reset_keep_image_pinned() {
    let s = world();
    let mut c = bring_up(&s);
    let frame = Frame::single(48);
    c.submit(&s, frame, IMAGE).unwrap();
    assert_eq!(s.run_within(us(1), c.stop(&s)), None);
    assert_eq!(c.pending(), Some(frame));
    s.with_device(|m, _| m.inject(Inject::Reset));
    assert!(matches!(s.run(c.stop(&s)), Err(Error::Timeout { .. })));
    assert_eq!(c.pending(), Some(frame));
    s.with_device(|m, _| m.inject(Inject::Recover));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.pending(), None);
}

#[test]
fn backend_startup_survives_reset_and_checks_every_write() {
    use pablo_cmdq::Startup;
    for (mode, expected) in [
        (Startup::HardwareFinish, [0, 0, 0]),
        (Startup::IgnorePready, [1, 1, 1]),
        (Startup::IgnoreInterrupt, [1, 0, 0]),
    ] {
        let s = world();
        let mut c = Controller::<_>::with_startup(s.mmio(), None, cfg(), mode).unwrap();
        assert_eq!(c.startup(), mode);
        s.run(c.start(&s)).unwrap();
        s.run(c.recover(&s)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(
                [
                    r::AUTO_IGNORE_INTERRUPT_ENABLE,
                    r::AUTO_IGNORE_PREADY_ENABLE,
                    r::DEBUG_CLOCK_ENABLE
                ]
                .map(|reg| m.word(reg)),
                expected
            );
        });
    }
    let s = world();
    s.with_device(|m, _| m.inject(Inject::Discard(r::DEBUG_CLOCK_ENABLE)));
    let mut c =
        Controller::<_>::with_startup(s.mmio(), None, cfg(), Startup::IgnorePready).unwrap();
    assert_eq!(
        s.run(c.start(&s)),
        Err(Fault::Readback(r::DEBUG_CLOCK_ENABLE.offset).into())
    );
    assert_eq!(c.state(), State::Failed);
}

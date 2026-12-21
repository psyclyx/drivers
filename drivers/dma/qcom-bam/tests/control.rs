//! Local reset, shared EE permissions, retained requests and recovery.
mod common;
use common::*;
use dma::bam::{Descriptor, Flags, Pipe};
use hw::{BusAddr, DmaBuffer, Mmio, Segment, dma::HostDma, testing::ZeroMmio, time::us};
use qcom_bam::{
    Buffer, Config, Controller, Error, Fault, Invalid, Layout, Owner, State, Unsupported, Wait,
    regs::{self, PipeControl},
};
use qcom_bam_model::{Fault as Inject, ModelConfig};
use sim::DMA_BASE;

#[test]
fn attachment_is_passive() {
    let s = world();
    let mut slots = Slots::<4>::new();
    for i in 0..6 {
        let mut cfg = config();
        match i {
            0 => cfg.ee = 16,
            1 => cfg.channels[1].id = TX,
            2 => cfg.channels[0].group = 32,
            3 => cfg.channels[0].id = 31,
            4 => cfg.channels[0].threshold = 0,
            _ => cfg.dma_bits = 35,
        }
        assert!(Controller::new(s.mmio(), slots.buffers(&s), cfg).is_err());
    }
    let mut c = slots.host(&s, config());
    assert_eq!(c.state(), State::New);
    assert_eq!(
        c.poll(&s, Pipe::Consumer),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(s.records().len(), 0);
    assert_eq!(c.free(Pipe::Consumer), 0);
}
#[test]
fn bad_fifo_intervals() {
    for (addr, len) in [
        (1, 32),
        (0, 31),
        (0xff8, 32),
        (0x1000, 32),
        (0x1_0000_0000, 32),
        (u64::MAX - 7, 32),
    ] {
        let mut slots = Slots::<4>::new();
        let [tx, rx] = &mut slots.0;
        let buffers = [
            Buffer::new(HostDma::new(vec![0; len], BusAddr(addr)), tx),
            Buffer::new(HostDma::new(vec![0; 32], BusAddr(0x1000)), rx),
        ];
        assert!(Controller::new(ZeroMmio, buffers, config()).is_err());
    }
    let mut slots = Slots::<1>::new();
    let s = world();
    assert!(matches!(
        Controller::new(s.mmio(), slots.buffers(&s), config()),
        Err(Error::Invalid(Invalid::Ring))
    ));
}
#[test]
fn layouts_and_reset() {
    for layout in [Layout::V1_4, Layout::V1_7, Layout::V2_0] {
        let s = world_with(ModelConfig::new(layout, EE), DMA_BASE);
        let mut slots = Slots::<4>::new();
        let mut cfg = Config { layout, ..config() };
        cfg.channels[1].streaming = true;
        let mut host = slots.host(&s, cfg);
        let env = layout.environment(EE);
        let m = s.mmio();
        let tx = layout.channel(TX);
        let rx = layout.channel(RX);
        s.run(host.start(&s)).unwrap();
        assert!(host.identity().unwrap().extended);
        assert_eq!(m.read(env.mask), (1 << 31) | (1 << TX) | (1 << RX));
        assert_eq!(m.read(tx.sizes), 32);
        assert_eq!(m.read(tx.ctrl).get(PipeControl::LOCK_GROUP), 5);
        assert!(!m.read(tx.ctrl).is_set(PipeControl::DIRECTION));
        assert!(m.read(rx.ctrl).is_set(PipeControl::DIRECTION));
        assert!(m.read(rx.ctrl).is_set(PipeControl::SYS_STRM));
        assert_eq!(host.free(Pipe::Producer), 3);
        assert_eq!(s.run(host.start(&s)), Err(Error::Invalid(Invalid::State)));
        s.run(host.stop(&s)).unwrap();
        assert_eq!(m.read(env.mask), 0);
        assert_eq!(m.read(tx.ctrl).0, 0);
        assert_eq!(m.read(rx.ctrl).0, 0);
        assert_eq!(host.state(), State::Stopped);
        s.run(host.start(&s)).unwrap();
        s.run(host.stop(&s)).unwrap();
        let buffers = host.into_buffers();
        assert!(buffers.iter().all(|buf| buf.dma.len() == 32));
    }
}
#[test]
fn dropped_fifo_or_interrupt_programming_prevents_use() {
    for layout in [Layout::V1_4, Layout::V1_7, Layout::V2_0] {
        let tx = layout.channel(TX);
        let rx = layout.channel(RX);
        for off in [
            regs::v14::DESC_CNT_TRSHLD.offset,
            regs::v14::IRQ_EN.offset,
            tx.base.offset,
            tx.high.offset,
            tx.enable.offset,
            tx.threshold.offset,
            rx.base.offset,
            rx.high.offset,
            rx.enable.offset,
            rx.threshold.offset,
            layout.environment(EE).mask.offset,
        ] {
            let s = world_with(ModelConfig::new(layout, EE), HIGH);
            let mut slots = Slots::<4>::new();
            let mut c = slots.host(
                &s,
                Config {
                    dma_bits: 36,
                    layout,
                    ..config()
                },
            );
            s.with_device(|m, _| m.inject(Inject::Ignore(off)));
            assert_eq!(
                s.run(c.start(&s)),
                Err(Fault::Configuration.into()),
                "{layout:?} offset {off:#x}"
            );
            assert_eq!(c.state(), State::Failed);
            assert_eq!(s.with_device(|m, _| m.processed), 0);
            assert_eq!(c.free(Pipe::Consumer), 0);
            s.run(c.stop(&s)).unwrap();
            for pipe in [tx, rx] {
                assert!(!s.mmio().read(pipe.ctrl).is_set(PipeControl::EN));
            }
            s.run(c.start(&s)).unwrap();
            assert_eq!(s.mmio().read(tx.high), 9);
            s.run(c.stop(&s)).unwrap();
        }
    }
}

#[test]
fn failed_shared_mask_release_keeps_descriptors_and_foreign_irqs() {
    for owner in [Owner::Remote, Owner::Granted] {
        let s = world_with(
            ModelConfig {
                enabled: true,
                ..MODEL
            },
            DMA_BASE,
        );
        let env = LAYOUT.environment(EE);
        let unrelated = !((1u32 << TX) | (1 << RX));
        s.mmio().write(env.mask, unrelated);
        let mut slots = Slots::<4>::new();
        let mut c = slots.host(&s, Config { owner, ..config() });
        s.run(c.start(&s)).unwrap();
        assert_eq!(s.mmio().read(env.mask), u32::MAX);
        let buf = s.alloc(16, 4);
        let desc = Descriptor::new(Segment::new(buf.bus_addr(), 16), Flags::INT);
        c.submit(&s, Pipe::Producer, &[desc]).unwrap();
        s.with_device(|m, _| m.inject(Inject::Ignore(env.mask.offset)));
        assert_eq!(s.run(c.stop(&s)), Err(Fault::Configuration.into()));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.cursor(Pipe::Producer).pending(), 1);
        assert_eq!(s.mmio().read(env.mask), u32::MAX);
        s.run(c.stop(&s)).unwrap();
        assert_eq!(s.mmio().read(env.mask), unrelated);
        assert_eq!(c.cursor(Pipe::Producer).pending(), 0);
        assert_eq!(s.mmio().read(regs::v14::CTRL).0, 2);
    }
}

#[test]
fn remote_enable_and_unrelated_routes() {
    for owner in [Owner::Remote, Owner::Granted] {
        let s = world_with(
            ModelConfig {
                enabled: true,
                ..MODEL
            },
            DMA_BASE,
        );
        let mut slots = Slots::<3>::new();
        let mut cfg = config();
        cfg.owner = owner;
        let mut c = slots.host(&s, cfg);
        let m = s.mmio();
        let env = LAYOUT.environment(EE);
        let mask = (1 << 31) | 1;
        m.write(env.mask, mask);
        m.write(regs::v14::DESC_CNT_TRSHLD, 17);
        s.run(c.start(&s)).unwrap();
        assert_eq!(m.read(env.mask), mask | 0x0c);
        s.run(c.stop(&s)).unwrap();
        assert_eq!(m.read(env.mask), mask);
        assert_eq!(m.read(regs::v14::CTRL).0, 2);
        assert_eq!(m.read(regs::v14::DESC_CNT_TRSHLD), 17);
    }
}
#[test]
fn remote_rejects_busy_or_missing_grants() {
    let mut cfg = config();
    cfg.owner = Owner::Granted;
    let mut slots = Slots::<4>::new();
    for granted in [false, true] {
        let s = world_with(
            ModelConfig {
                enabled: true,
                grants: if granted { 12 } else { 4 },
                ..MODEL
            },
            DMA_BASE,
        );
        let reg = LAYOUT.channel(TX).ctrl;
        s.mmio().write(reg, PipeControl(2));
        let mut c = slots.host(&s, cfg);
        let expected = if granted { Fault::Busy } else { Fault::Denied };
        assert_eq!(s.run(c.start(&s)), Err(Error::Device(expected)));
        s.run(c.stop(&s)).unwrap();
        assert_eq!(s.mmio().read(reg), PipeControl(2));
    }
}
#[test]
fn external_reset_invalidates_pending_descriptors() {
    let s = world_with(
        ModelConfig {
            enabled: true,
            ..MODEL
        },
        DMA_BASE,
    );
    let mut slots = Slots::<4>::new();
    let mut c = slots.host(&s, Config::remote(LAYOUT, EE, TX, RX));
    s.run(c.start(&s)).unwrap();
    let mem = s.alloc(64, 4);
    let desc = Descriptor::new(Segment::new(mem.bus_addr(), 64), Flags::INT);
    c.submit(&s, Pipe::Producer, &[desc]).unwrap();
    s.with_device(|m, _| m.remote_enable(false));
    assert_eq!(
        c.poll(&s, Pipe::Producer),
        Err(Error::Device(Fault::Denied))
    );
    assert_eq!(c.cursor(Pipe::Producer).pending(), 1);
    assert_eq!(s.run(c.stop(&s)), Err(Error::Device(Fault::Denied)));
    c.after_reset(&s);
    assert_eq!(c.cursor(Pipe::Producer).pending(), 0);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn global_timeout_and_cancelled_handoff() {
    let s = world();
    let mut slots = Slots::<4>::new();
    let mut c = slots.host(&s, config());
    s.with_device(|m, _| m.inject(Inject::Enable));
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Enabled,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    s.run(c.stop(&s)).unwrap();
    assert!(s.run_within(us(50), c.start(&s)).is_none());
    assert_eq!(c.state(), State::Starting);
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.release());
    s.run(c.start(&s)).unwrap();
}
#[test]
fn interrupted_partial_start_and_retry() {
    let s = world();
    let mut slots = Slots::<4>::new();
    let mut c = slots.host(&s, config());
    s.with_device(|m, _| m.inject(Inject::Start(RX)));
    assert!(s.run_within(us(40), c.start(&s)).is_none());
    assert!(
        s.mmio()
            .read(LAYOUT.channel(TX).ctrl)
            .is_set(PipeControl::EN)
    );
    s.run(c.stop(&s)).unwrap();
    assert!(
        !s.mmio()
            .read(LAYOUT.channel(TX).ctrl)
            .is_set(PipeControl::EN)
    );
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Pipe,
            ..
        })
    ));
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.release());
    s.run(c.start(&s)).unwrap();
}
#[test]
fn blocked_stop_keeps_ownership() {
    let s = world();
    let mut slots = Slots::<4>::new();
    let mut c = slots.up(&s);
    let mem = s.alloc(20, 4);
    let desc = Descriptor::new(Segment::new(mem.bus_addr(), 20), Flags::INT);
    c.submit(&s, Pipe::Producer, &[desc]).unwrap();
    s.with_device(|m, _| m.inject(Inject::Reset(RX)));
    assert!(matches!(
        s.run(c.stop(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Pipe,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.cursor(Pipe::Producer).pending(), 1);
    s.with_device(|m, _| m.release());
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.cursor(Pipe::Producer).pending(), 0);
}
#[test]
fn halt_failure_and_shutdown() {
    let s = world();
    let mut slots = Slots::<4>::new();
    let mut c = slots.up(&s);
    s.with_device(|m, _| m.inject(Inject::Halt(RX)));
    assert!(matches!(
        s.run(c.pause(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Halt,
            ..
        })
    ));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn feature_and_pipe_preflight() {
    for (model, error) in [
        (
            ModelConfig {
                revision: 1,
                ..MODEL
            },
            Error::Unsupported(Unsupported::Revision(1)),
        ),
        (
            ModelConfig { pipes: 3, ..MODEL },
            Error::Invalid(Invalid::Pipe),
        ),
        (
            ModelConfig {
                environments: 1,
                ..MODEL
            },
            Error::Invalid(Invalid::Pipe),
        ),
        (
            ModelConfig {
                extended: false,
                ..MODEL
            },
            Error::Unsupported(Unsupported::Width),
        ),
    ] {
        let s = world_with(model, DMA_BASE);
        let mut slots = Slots::<2>::new();
        let mut c = slots.host(
            &s,
            Config {
                dma_bits: 36,
                ..config()
            },
        );
        assert_eq!(s.run(c.start(&s)), Err(error));
        assert_eq!(s.mmio().read(regs::v14::CTRL).0, 0);
    }
}

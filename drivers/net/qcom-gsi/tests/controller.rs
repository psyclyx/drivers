//! AP firmware setup, command retries, interrupt delivery and cancellation.
mod common;
use common::{boot, config, once, open, ring};
use hw::{
    Bound, BusAddr, NopHal,
    dma::HostDma,
    testing::ZeroMmio,
    time::{ms, us},
};
use qcom_gsi::{
    Buffers, Channel, ChannelKind, Config, Controller, Error, EventRing, Fault, FlowState, Invalid,
    Part, QueueState, Queues, Remote, RemoteOp, RemoteReply, RingBuffers, Slot, State, Unsupported,
    Wait, regs,
};
use qcom_gsi_model::{Fault as Inject, Model, ModelConfig};
use sim::{DMA_BASE, Sim};
#[test]
fn secure_or_manual_firmware_handoff() {
    let s = Sim::new(
        Model::new(ModelConfig {
            enabled: false,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), config());
    assert_eq!(c.state(), State::New);
    assert!(matches!(
        s.run(c.handoff(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Firmware,
            ..
        })
    ));
    assert_eq!(c.prepare(&s, 3), Err(Invalid::Address.into()));
    c.prepare(&s, 0x4000).unwrap();
    assert_eq!(c.state(), State::Prepared);
    s.with_device(|m, _| {
        assert_eq!(m.get(regs::GSI_PERIPH_BASE_ADDR_LSB), 0x4000);
        assert_eq!(m.get(regs::IRAM_PTR_CH_DB), 2);
        assert_eq!(m.get(regs::IRAM_PTR_MSI_DB), 18);
        assert_eq!(m.get(regs::IC_BCK_PRS_MSB.at(10, 8)), 0xff03_ffff);
    });
    c.enable(&s).unwrap();
    assert_eq!(c.state(), State::Enabling);
    let caps = s.run(c.handoff(&s)).unwrap();
    assert_eq!((caps.events, caps.channels), (16, 16));
    assert_eq!(c.state(), State::Running);
    assert_eq!(s.run(c.handoff(&s)), Err(Invalid::State.into()));
    c.shutdown(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(c.prepare(&s, 0), Err(Invalid::State.into()));
    s.with_device(|m, _| m.set(regs::HW_PARAM_2, 8));
    assert_eq!(s.run(c.handoff(&s)), Err(Unsupported::Limits.into()));
    s.with_device(|m, _| m.vanish());
    assert_eq!(s.run(c.handoff(&s)), Err(Error::Gone));
}
#[test]
fn generic_commands_retain_device_scratch_and_accept_split_irqs() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    c.parameters(Some(true), Some(0x40)).unwrap();
    let mut request = Remote::new(1, 5, RemoteOp::QueryFlow);
    request.secondary = true;
    let irq = c.irq_handle();
    c.submit_remote(&s, request).unwrap();
    assert_eq!(c.pending_remote(), Some(request));
    assert_eq!(c.parameters(None, None), Err(Invalid::State.into()));
    assert_eq!(c.poll_remote(), Ok(None));
    assert_eq!(c.submit_remote(&s, request), Err(Invalid::Busy.into()));
    s.advance(us(15));
    assert!(s.irq_asserted());
    let saved = irq.take_irq().unwrap();
    assert!(!s.irq_asserted());
    c.on_irq(saved).unwrap();
    assert_eq!(
        c.poll_remote(),
        Ok(Some(RemoteReply::Flow(FlowState::Secondary)))
    );
    assert_eq!(c.poll_remote(), Err(Invalid::Command.into()));
    s.with_device(|m, _| {
        assert_eq!(m.get(regs::CNTXT_SCRATCH_0) & 0xff00_8000, 0x4000_8000);
        assert_eq!(m.commands.as_slice(), &[(regs::GENERIC_CMD, 0x0100_04a5)]);
        assert_eq!(m.get(regs::CNTXT_GLOB_IRQ_EN), 1);
    });
}
#[test]
fn remote_retry_results_timeout_and_resume() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut cfg = config();
    cfg.retries.disable = 2;
    let mut c = Controller::new(s.mmio(), cfg);
    s.run(c.handoff(&s)).unwrap();
    let r = Remote::new(2, 7, RemoteOp::DisableFlow);
    s.with_device(|m, _| {
        m.replies.extend([
            (6, 0),
            (6, 0),
            (1, 0),
            (2, 0),
            (7, 0),
            (6, 0),
            (6, 0),
            (6, 0),
        ]);
    });
    assert_eq!(s.run(c.remote(&s, r)), Ok(RemoteReply::Done));
    assert_eq!(s.run(c.remote(&s, r)), Ok(RemoteReply::NotRunning));
    assert_eq!(s.run(c.remote(&s, r)), Err(Fault::Remote(7).into()));
    assert_eq!(s.run(c.remote(&s, r)), Ok(RemoteReply::Retry));
    s.with_device(|m, _| m.inject(Inject::Stall(true)));
    assert!(matches!(
        s.run(c.remote(&s, r)),
        Err(Error::Timeout {
            waiting_for: Wait::Remote,
            ..
        })
    ));
    assert_eq!(
        s.run(c.remote(&s, Remote::new(1, 1, RemoteOp::Halt))),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.shutdown(&s), Err(Invalid::Busy.into()));
    s.with_device(|m, _| m.inject(Inject::Stall(false)));
    assert_eq!(s.run(c.remote(&s, r)), Ok(RemoteReply::Done));
    s.with_device(|m, _| assert_eq!(m.commands.len(), 9));
    c.shutdown(&s).unwrap();
}
#[test]
fn resource_failure_and_cancellation_can_release_partial_allocations() {
    for fail in 0..3 {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut c = boot(&s);
        let mut slots = [Slot::new(); 8];
        let mut q = Queues::new(
            s.mmio(),
            EventRing::new(2),
            Buffers {
                events: s.alloc(128, 128),
                update: None,
                channels: [ring(&s, 3, ChannelKind::Command, &mut slots)],
            },
        )
        .unwrap();
        if fail == 0 {
            s.with_device(|m, _| m.inject(Inject::Exhausted));
            assert!(matches!(
                s.run(c.setup(&s, &mut q)),
                Err(Error::Device(Fault::Global(_)))
            ));
        } else if fail == 1 {
            once(c.setup(&s, &mut q));
        } else {
            s.with_device(|m, _| m.inject(Inject::Stall(true)));
            assert!(matches!(
                s.run(c.setup(&s, &mut q)),
                Err(Error::Timeout {
                    waiting_for: Wait::Event,
                    ..
                })
            ));
            s.with_device(|m, _| m.inject(Inject::Stall(false)));
        }
        assert_eq!(q.state(), QueueState::Allocating);
        assert_eq!(c.shutdown(&s), Err(Invalid::Busy.into()));
        if fail == 1 {
            s.run(c.setup(&s, &mut q)).unwrap();
            once(c.start(&s, &mut q));
        }
        s.run(c.release(&s, &mut q)).unwrap();
        assert_eq!(q.state(), QueueState::Released);
        c.shutdown(&s).unwrap();
    }
}
#[test]
fn dropped_stop_resumes_and_reset_preserves_leases() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    let mut slots = [Slot::new(); 8];
    let mut q = open(&s, &mut c, ChannelKind::Command, &mut slots);
    s.with_device(|m, _| {
        m.defer = true;
        m.stop_busy = 2;
    });
    q.submit(&s, 0, &[Part::Nop], 67, true).unwrap();
    q.stage(0, &[Part::Nop], 72, true).unwrap();
    assert_eq!(q.cancelled(), None);
    once(c.stop(&s, &mut q));
    assert_eq!(q.state(), QueueState::Pausing);
    assert_eq!(
        q.stage(0, &[Part::Nop], 1, true),
        Err(Invalid::State.into())
    );
    s.run(c.stop(&s, &mut q)).unwrap();
    assert!(s.now().as_nanos() >= 3_000_000);
    assert_eq!(q.state(), QueueState::Paused);
    assert_eq!(q.cancelled(), None);
    s.run(c.start(&s, &mut q)).unwrap();
    once(c.reset(&s, &mut q));
    s.run(c.reset(&s, &mut q)).unwrap();
    assert_eq!(s.run(c.start(&s, &mut q)), Err(Invalid::Busy.into()));
    assert_eq!(q.cancelled().unwrap().tag, 67);
    assert_eq!(q.cancelled().unwrap().tag, 72);
    assert_eq!(q.cancelled(), None);
    s.run(c.start(&s, &mut q)).unwrap();
    once(c.release(&s, &mut q));
    s.run(c.release(&s, &mut q)).unwrap();
    c.shutdown(&s).unwrap();
}
#[test]
fn collision_and_fault_sources_preserve_unrelated_events() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    let mut alpha = [Slot::new(); 8];
    let mut beta = [Slot::new(); 8];
    let mut q = open(&s, &mut c, ChannelKind::Transmit, &mut alpha);
    let mut r = Queues::new(
        s.mmio(),
        EventRing::new(7),
        Buffers {
            events: s.alloc(128, 128),
            update: None,
            channels: [ring(&s, 3, ChannelKind::Transmit, &mut beta)],
        },
    )
    .unwrap();
    assert_eq!(s.run(c.setup(&s, &mut r)), Err(Invalid::Busy.into()));
    q.submit(&s, 0, &[Part::Nop], 1, true).unwrap();
    s.with_device(|m, _| {
        m.fault(0x0218_1000);
        m.set(regs::CNTXT_GSI_IRQ_STTS, 4);
    });
    let irq = c.irq_handle().take_irq().unwrap();
    let log = irq.error.unwrap();
    assert_eq!(log.get(regs::Log::INDEX), 3);
    assert_eq!(c.on_irq(irq), Err(Fault::General(4).into()));
    assert_eq!(c.take_ready(), 1 << 5);
    assert_eq!(c.take_ready(), 0);
    assert_eq!(q.poll(&s).unwrap().unwrap().transaction.tag, 1);
    assert!(!s.irq_asserted());
    s.run(c.release(&s, &mut q)).unwrap();
    s.run(c.setup(&s, &mut r)).unwrap();
    s.run(c.release(&s, &mut r)).unwrap();
}
#[test]
fn unresponsive_channel_requires_confirmed_dma_reset() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    let mut slots = [Slot::new(); 4];
    let mut q = open(&s, &mut c, ChannelKind::Command, &mut slots);
    s.with_device(|m, _| {
        m.defer = true;
        m.inject(Inject::Stall(true));
    });
    q.submit(&s, 0, &[Part::Nop], 100, false).unwrap();
    assert!(matches!(
        s.run(q.wait(&s, Bound::new(us(5), us(1)))),
        Err(Error::Timeout {
            waiting_for: Wait::Transfer,
            ..
        })
    ));
    assert!(matches!(
        s.run(c.release(&s, &mut q)),
        Err(Error::Timeout {
            waiting_for: Wait::Channel,
            ..
        })
    ));
    assert_eq!(q.cancelled(), None);
    c.lost(&s);
    q.lost(&s);
    assert_eq!(q.cancelled().unwrap().tag, 100);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn bounded_send_futures() {
    let h = NopHal::new();
    let mut c = Controller::new(ZeroMmio, Config::LINUX);
    let mut slots = [Slot::new(); 4];
    let mut q = Queues::new(
        ZeroMmio,
        EventRing::new(1),
        Buffers {
            events: HostDma::new([0; 64], BusAddr(64)),
            update: None,
            channels: [RingBuffers {
                channel: Channel::new(2, ChannelKind::Transmit, 2),
                ring: HostDma::new([0; 64], BusAddr(128)),
                slots: &mut slots,
            }],
        },
    )
    .unwrap();
    {
        let f = c.handoff(&h);
        hw::testing::assert_send(&f);
        println!("handoff {}", size_of_val(&f));
    }
    {
        let mut group = q.group();
        {
            let f = group.pause(&mut c, &h);
            hw::testing::assert_send(&f);
            println!("group pause {}", size_of_val(&f));
        }
        {
            let f = group.start(&mut c, &h);
            hw::testing::assert_send(&f);
            println!("group start {}", size_of_val(&f));
        }
    }
    {
        let f = c.setup(&h, &mut q);
        hw::testing::assert_send(&f);
        println!("setup {}", size_of_val(&f));
    }
    {
        let f = c.start(&h, &mut q);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h, &mut q);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = c.reset(&h, &mut q);
        hw::testing::assert_send(&f);
        println!("reset {}", size_of_val(&f));
    }
    {
        let f = c.release(&h, &mut q);
        hw::testing::assert_send(&f);
        println!("release {}", size_of_val(&f));
    }
    {
        let f = c.remote(&h, Remote::new(1, 3, RemoteOp::Halt));
        hw::testing::assert_send(&f);
        println!("remote {}", size_of_val(&f));
    }
    {
        let f = q.wait(&h, Bound::new(ms(10), us(15)));
        hw::testing::assert_send(&f);
        println!("wait {}", size_of_val(&f));
    }
}

#[test]
fn register_widths_and_injection() {
    use hw::Mmio;
    let cfg = ModelConfig {
        channels: 3,
        events: 4,
        latency: us(33),
        ..ModelConfig::default()
    };
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let io = s.mmio();
    let base = regs::GSI_PERIPH_BASE_ADDR_LSB.offset;
    io.write64(base, 0x8888_aaaa_4321_ddee);
    io.write8(base + 1, 0x55);
    io.write16(base + 6, 0xbbaa);
    assert_eq!(io.read64(base), 0xbbaa_aaaa_4321_55ee);
    assert_eq!(io.read16(base + 2), 0x4321);
    s.with_device(|m, _| {
        assert_eq!(m.config(), cfg);
        m.inject(Inject::Global(0xbad));
        assert_eq!(m.get(regs::ERROR_LOG), 0xbad);
        m.vanish();
    });
    io.write32(base, 0);
    assert_eq!(io.read64(base), u64::MAX);
    s.with_device(|m, _| assert_eq!(m.get(regs::GSI_PERIPH_BASE_ADDR_LSB), 0x4321_55ee));
}
#[test]
fn a_new_owner_frees_what_a_dead_one_has_left() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    let mut slots = [Slot::new(); 8];
    let q = open(&s, &mut c, ChannelKind::Command, &mut slots);
    assert_eq!(s.run(c.reclaim(&s)), Err(Invalid::Busy.into()));
    // Its driver ends without a word, and the firmware goes on.
    drop((q, c));
    let mut c = boot(&s);
    let mut slots = [Slot::new(); 8];
    let buffers = Buffers {
        channels: [ring(&s, 3, ChannelKind::Command, &mut slots)],
        events: s.alloc(128, 128),
        update: None,
    };
    let mut q = Queues::new(s.mmio(), EventRing::new(5), buffers).unwrap();
    assert_eq!(s.run(c.setup(&s, &mut q)), Err(Invalid::Busy.into()));
    s.with_device(|m, _| m.stop_busy = 2);
    once(c.reclaim(&s));
    assert!(s.run(c.reclaim(&s)).unwrap() >= 1);
    assert_eq!(s.run(c.reclaim(&s)), Ok(0));
    s.run(c.setup(&s, &mut q)).unwrap();
    s.run(c.start(&s, &mut q)).unwrap();
    q.submit(&s, 0, &[Part::Nop], 67, true).unwrap();
    assert_eq!(
        s.run(q.wait(&s, config().timeouts.command))
            .unwrap()
            .transaction
            .tag,
        67
    );
    s.run(c.release(&s, &mut q)).unwrap();
    c.shutdown(&s).unwrap();
}

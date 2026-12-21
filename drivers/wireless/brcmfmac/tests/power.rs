//! Host sleep, runtime in-band wake and command deadlines.
mod common;
use brcmfmac::{
    Buffer, Completion, Error, Fault, Features, Flow, Invalid, Mailbox, Poll, Power, Ring, Slot,
    State, Wait, Wake,
};
use brcmfmac_model::{Fault as Inject, ModelConfig};
use common::*;
use hw::time::ms;

#[test]
fn d3_both_mailboxes_and_resume() {
    for mechanism in [Features::MAILBOX, Features::NONE] {
        let mut flows = [Flow::EMPTY; 2];
        let mut slots = [Slot::EMPTY; 8];
        let c = ModelConfig {
            features: ModelConfig::default().features | mechanism,
            ..ModelConfig::default()
        };
        let (s, mut d, p) = running(c, Wake::InBand, &mut flows, &mut slots);
        let rx = s.alloc(128, 8);
        d.post(&s, Buffer::Receive, segment(&rx), 1).unwrap();
        let mut pending = Vec::new();
        s.run(d.suspend(&s, |c| pending.push(c))).unwrap();
        assert_eq!(pending, [Completion::Mailbox(Mailbox::D3_ACK)]);
        assert_eq!(d.controller().state(), State::Suspended);
        assert_eq!(d.power(), Power::D3);
        assert!(!s.with_device(|m, cx| m.receive(cx, 0, b"asleep", 2)));
        assert_eq!(
            d.post(&s, Buffer::Receive, segment(&rx), 2),
            Err(Invalid::State.into())
        );
        s.run(d.resume(&s)).unwrap();
        assert!(s.with_device(|m, cx| m.receive(cx, 0, b"awake", 2)));
        assert!(matches!(
            d.poll(&s, Ring::Receive),
            Ok(Poll::Item(Completion::Receive { cookie: 1, .. }))
        ));
        s.run(d.stop(&s, &p)).unwrap();
    }
}

#[test]
fn in_band_sleep_and_exit_note() {
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    s.run(d.allow_sleep(&s)).unwrap();
    assert_eq!(d.power(), Power::Released);
    assert_eq!(
        d.poll(&s, Ring::Control),
        Ok(Poll::Item(Completion::Mailbox(Mailbox::SLEEP)))
    );
    assert_eq!(d.power(), Power::Requested);
    s.run(d.answer_sleep(&s, true)).unwrap();
    assert_eq!(d.power(), Power::Asleep);
    let before = s.records().len();
    assert_eq!(d.poll(&s, Ring::Control), Err(Invalid::State.into()));
    assert_eq!(d.take_mailbox(), Err(Invalid::State.into()));
    assert_eq!(s.records().len(), before);
    assert_eq!(d.create(&s, KEY), Err(Invalid::State.into()));
    let mut items = Vec::new();
    s.run(d.wake(&s, |item| items.push(item))).unwrap();
    assert_eq!(items, [Completion::Mailbox(Mailbox::AWAKE)]);
    assert_eq!(d.power(), Power::Active);
    s.with_device(|m, _| assert_eq!(m.mailbox, [0x20, 2, 0x40]));
    d.create(&s, KEY).unwrap();
    assert_eq!(s.run(d.suspend(&s, |_| {})), Err(Invalid::Busy.into()));
}

#[test]
fn reject_unsolicited_sleep_and_fatal_trap() {
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    s.with_device(|m, cx| m.indicate(cx, 2));
    d.poll(&s, Ring::Control).unwrap();
    s.run(d.answer_sleep(&s, false)).unwrap();
    s.with_device(|m, cx| {
        assert_eq!(m.mailbox, [4]);
        m.indicate(cx, 1 << 28);
    });
    assert_eq!(d.poll(&s, Ring::Control), Err(Fault::Halt.into()));
    assert_eq!(d.power(), Power::Halted);
    // No late wake or D3 reply can recover a trapped firmware session.
    s.with_device(|m, cx| m.indicate(cx, Mailbox::AWAKE.0));
    let before = s.records().len();
    assert_eq!(d.take_mailbox(), Err(Fault::Halt.into()));
    assert_eq!(d.poll(&s, Ring::Control), Err(Fault::Halt.into()));
    assert_eq!(d.power(), Power::Halted);
    assert_eq!(s.records().len(), before);
    s.run(d.stop(&s, &p)).unwrap();
}

#[test]
fn d3_timeout_never_recycles_packets() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 8];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    let event = s.alloc(64, 8);
    d.post(&s, Buffer::Event, segment(&event), 99).unwrap();
    s.with_device(|m, _| m.inject(Inject::Sleep));
    let result = s.run_within(ms(1), d.suspend(&s, |_| {})).expect("bounded");
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Sleep,
            ..
        })
    ));
    assert_eq!(d.controller().state(), State::Suspending);
    assert_eq!(d.outstanding().count(), 1);
    s.run(d.stop(&s, &p)).unwrap();
    assert_eq!(d.controller().state(), State::Stopped);
}

#[test]
fn busy_legacy_mailbox_is_never_overwritten() {
    let mut flows = [Flow::EMPTY; 2];
    let mut slots = [Slot::EMPTY; 8];
    let c = ModelConfig {
        features: ModelConfig::default().features | Features::MAILBOX,
        ..ModelConfig::default()
    };
    let (s, mut d, _) = running(c, Wake::InBand, &mut flows, &mut slots);
    s.with_device(|m, _| m.inject(Inject::Mailbox));
    s.run(d.allow_sleep(&s)).unwrap();
    assert!(matches!(
        s.run(d.wake(&s, |_| {})),
        Err(Error::Timeout {
            waiting_for: Wait::Mailbox,
            ..
        })
    ));
    assert_eq!(d.power(), Power::Released);
    assert_eq!(d.take_mailbox(), Ok(Mailbox::NONE));
}

#[test]
fn cancellation_and_isolation() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 2];
    let (s, mut d, _) = active(&mut flows, &mut slots);
    s.with_device(|m, _| m.inject(Inject::Sleep));
    assert!(
        s.run_within(hw::time::us(5), d.suspend(&s, |_| {}))
            .is_none()
    );
    assert_eq!(d.controller().state(), State::Suspending);
    let irq = d.controller().irq_handle();
    s.with_device(|m, _| m.vanish());
    assert_eq!(irq.take_irq(), Err(Error::Gone));
    d.release_removed(&s);
    assert_eq!(d.controller().state(), State::Stopped);
}

#[test]
fn external_device_and_host_wake_over_gpio() {
    use brcmfmac::{Signals, Timing};
    use exynos_pinctrl::{Controller, Group, Mode};
    use exynos_pinctrl_model::PinModel;
    use gpio::{Bias, Gpio, Line, Trigger};
    let group = Group::Peric0;
    let pins = sim::Sim::new(PinModel::new(group), sim::DMA_BASE);
    let mut io = Controller::new(pins.mmio(), group);
    let pin = |i| group.pin(0, i).unwrap();
    let lines = Signals {
        enable: Line {
            pin: pin(0),
            active_low: false,
        },
        device: Some(Line {
            pin: pin(1),
            active_low: true,
        }),
        host: Some(Line {
            pin: pin(2),
            active_low: false,
        }),
        timing: Timing::LINUX,
    };
    io.configure(pin(0), Mode::Output(false), Bias::None, 2)
        .unwrap();
    io.configure(pin(1), Mode::Output(true), Bias::None, 2)
        .unwrap();
    io.interrupt(pin(2), Trigger::Rising, None).unwrap();
    let start = pins.now();
    pins.run(lines.power_on(&pins, &mut io)).unwrap();
    assert!(pins.now().since(start) >= lines.timing.start);
    assert!(io.get(pin(0)).unwrap());
    lines.device_wake(&mut io, true).unwrap();
    assert!(!io.get(pin(1)).unwrap());
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, p) = running(
        ModelConfig::default(),
        Wake::External,
        &mut flows,
        &mut slots,
    );
    d.allow_external_sleep(&lines, &mut io).unwrap();
    assert!(io.get(pin(1)).unwrap());
    assert_eq!(d.power(), Power::Asleep);
    let before = s.records().len();
    assert_eq!(d.poll(&s, Ring::Control), Err(Invalid::State.into()));
    assert_eq!(d.take_mailbox(), Err(Invalid::State.into()));
    assert_eq!(s.records().len(), before);
    assert_eq!(d.create(&s, KEY), Err(Invalid::State.into()));
    pins.with_device(|m, _| m.input(pin(2), true));
    assert!(io.irq_handle().take_irq(pin(2)).unwrap());
    assert!(lines.host_wake(&io).unwrap());
    s.run(d.wake_external(&s, &lines, &mut io)).unwrap();
    assert_eq!(d.power(), Power::Active);
    assert!(!io.get(pin(1)).unwrap());
    assert_eq!(d.create(&s, KEY), Ok(2));
    s.run(d.stop(&s, &p)).unwrap();
    let start = pins.now();
    pins.run(lines.power_off(&pins, &mut io)).unwrap();
    assert!(pins.now().since(start) >= lines.timing.stop);
    assert!(!io.get(pin(0)).unwrap());
    assert!(io.get(pin(1)).unwrap());
}

#[test]
fn mailbox_mask_must_commit_before_link_transitions() {
    for resume in [false, true] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut d, p) = active(&mut flows, &mut slots);
        if resume {
            s.run(d.suspend(&s, |_| {})).unwrap();
        }
        s.with_device(|m, _| m.inject(Inject::Mask));
        let (result, wanted, state) = if resume {
            (s.run(d.resume(&s)), u16::MAX, State::Resuming)
        } else {
            (s.run(d.suspend(&s, |_| {})), 0, State::Suspending)
        };
        assert_eq!(
            result,
            Err(Fault::Mask {
                wanted,
                got: !wanted
            }
            .into())
        );
        assert_eq!(d.controller().state(), state);
        let before = s.records().len();
        assert_eq!(d.poll(&s, Ring::Control), Err(Invalid::State.into()));
        assert_eq!(d.take_mailbox(), Err(Invalid::State.into()));
        assert_eq!(s.records().len(), before);
        s.with_device(|m, _| m.inject(Inject::None));
        s.run(d.stop(&s, &p)).unwrap();
    }
}

#[test]
fn boot_invalidates_stale_doorbells() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    d.create(&s, KEY).unwrap();
    let old = d.controller().irq_handle().take_irq().unwrap();
    assert_ne!(old.0, 0);
    assert!(!s.irq_asserted());
    d.on_irq(old);
    s.run(d.stop(&s, &p)).unwrap();
    d.on_irq(old);
    assert_eq!(d.take_pending().0, 0);
    let (mut ctrl, arena) = d.into_buffers();
    s.run(ctrl.prepare(&s, &p)).unwrap();
    s.run(ctrl.boot(&s, &p, &image())).unwrap();
    let mut d = brcmfmac::Device::new(ctrl, arena, &mut flows, &mut slots);
    d.start(&s, DEPTHS, Wake::InBand).unwrap();
    d.on_irq(old);
    assert_eq!(d.take_pending().0, 0);
    d.create(&s, KEY).unwrap();
    d.on_irq(d.controller().irq_handle().take_irq().unwrap());
    assert_ne!(d.take_pending().0, 0);
    s.run(d.stop(&s, &p)).unwrap();
}

#[test]
fn external_gpio_failure_keeps_packet_queues_parked_until_readback() {
    struct Wire {
        high: bool,
        stuck: bool,
    }
    impl gpio::Gpio for Wire {
        type Pin = u8;
        type Error = hw::Kind;
        fn get(&self, _: u8) -> Result<bool, hw::Kind> {
            Ok(self.high)
        }
        fn set(&mut self, _: u8, high: bool) -> Result<(), hw::Kind> {
            if !self.stuck {
                self.high = high;
            }
            Ok(())
        }
    }
    for active_low in [false, true] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let (s, mut d, p) = running(
            ModelConfig::default(),
            Wake::External,
            &mut flows,
            &mut slots,
        );
        let signals = brcmfmac::Signals {
            enable: gpio::Line {
                pin: 0,
                active_low: false,
            },
            device: Some(gpio::Line { pin: 1, active_low }),
            host: None,
            timing: brcmfmac::Timing::LINUX,
        };
        let mut g = Wire {
            high: !active_low,
            stuck: true,
        };
        assert_eq!(
            d.allow_external_sleep(&signals, &mut g),
            Err(Fault::Gpio.into())
        );
        assert_eq!(d.power(), Power::Asleep);
        assert_eq!(d.create(&s, KEY), Err(Invalid::State.into()));
        g.stuck = false;
        s.run(d.wake_external(&s, &signals, &mut g)).unwrap();
        d.allow_external_sleep(&signals, &mut g).unwrap();
        g.stuck = true;
        assert_eq!(
            s.run(d.wake_external(&s, &signals, &mut g)),
            Err(Fault::Gpio.into())
        );
        assert_eq!(d.power(), Power::Waking);
        let before = s.records().len();
        assert_eq!(d.create(&s, KEY), Err(Invalid::State.into()));
        assert_eq!(d.poll(&s, Ring::Control), Err(Invalid::State.into()));
        assert_eq!(d.take_mailbox(), Err(Invalid::State.into()));
        assert_eq!(s.records().len(), before);
        g.stuck = false;
        s.run(d.wake_external(&s, &signals, &mut g)).unwrap();
        d.create(&s, KEY).unwrap();
        s.run(d.stop(&s, &p)).unwrap();
    }
}

#[test]
fn cold_boot_and_runtime_votes_preserve_independent_requests() {
    for (pcie, fast, direct) in [(67, 0x15, 0x48), (68, 0x15, 0x48), (130, 0x17, 0x4a)] {
        let (s, mut c, p) = world_with(ModelConfig {
            pcie,
            secure: pcie >= 74,
            ..ModelConfig::default()
        });
        s.with_device(|m, _| m.seed_requests(fast, direct));
        let requests = || s.with_device(|m, _| m.power_requests());
        s.run(c.prepare(&s, &p)).unwrap();
        let cold = (fast & !1 | 2, if pcie >= 68 { direct | 2 } else { direct });
        assert_eq!(requests(), cold);
        s.run(c.boot(&s, &p, &image())).unwrap();
        assert_eq!(requests(), cold);
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let mut d = brcmfmac::Device::new(c, s.alloc(4096, 128), &mut flows, &mut slots);
        s.with_device(|m, _| m.inject(Inject::DirectRequest));
        if cold.1 != direct {
            assert_eq!(
                d.start(&s, DEPTHS, Wake::InBand),
                Err(Fault::Domain {
                    direct: true,
                    mask: 0x200,
                    requested: false
                }
                .into())
            );
            assert_eq!(d.controller().state(), State::Ready);
            assert_eq!(requests(), cold);
        }
        s.with_device(|m, _| m.inject(Inject::None));
        d.start(&s, DEPTHS, Wake::InBand).unwrap();
        assert_eq!(requests(), (cold.0, direct));
        s.run(d.suspend(&s, |_| {})).unwrap();
        assert_eq!(requests(), (fast & !1, direct));
        s.run(d.resume(&s)).unwrap();
        assert_eq!(requests(), (cold.0, direct));
        s.run(d.stop(&s, &p)).unwrap();
        assert_eq!(requests(), (fast, direct));
    }
}

#[test]
fn restore_previous_domains_after_partial_boot() {
    for injected in [Inject::DirectRequest, Inject::PowerRequest, Inject::Boot] {
        let (s, mut c, p) = world();
        s.with_device(|m, _| {
            m.seed_requests(0x55, 0x14);
            m.inject(injected);
        });
        if injected == Inject::Boot {
            s.run(c.prepare(&s, &p)).unwrap();
            assert!(
                s.run_within(hw::time::us(5), c.boot(&s, &p, &image()))
                    .is_none()
            );
            assert_eq!(c.state(), State::Booting);
            assert_eq!(s.with_device(|m, _| m.power_requests()), (0x56, 0x16));
            s.with_device(|m, _| m.inject(Inject::DirectRequest));
            assert_eq!(
                s.run(c.stop(&s, &p)),
                Err(Fault::Domain {
                    direct: true,
                    mask: 0x200,
                    requested: false
                }
                .into())
            );
            assert_eq!(c.state(), State::Stopping);
        } else {
            assert!(matches!(
                s.run(c.prepare(&s, &p)),
                Err(Error::Device(Fault::Domain {
                    requested: true,
                    ..
                }))
            ));
        }
        s.with_device(|m, _| m.inject(Inject::None));
        s.run(c.stop(&s, &p)).unwrap();
        assert_eq!(s.with_device(|m, _| m.power_requests()), (0x55, 0x14));
    }
}

#[test]
fn denied_sleep_release_leaves_queues_parked() {
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let (s, mut d, p) = active(&mut flows, &mut slots);
    s.run(d.allow_sleep(&s)).unwrap();
    assert_eq!(
        d.poll(&s, Ring::Control),
        Ok(Poll::Item(Completion::Mailbox(Mailbox::SLEEP)))
    );
    s.with_device(|m, _| m.inject(Inject::PowerRequest));
    assert_eq!(
        s.run(d.answer_sleep(&s, true)),
        Err(Fault::Domain {
            direct: false,
            mask: 0x200,
            requested: false
        }
        .into())
    );
    assert_eq!(d.power(), Power::Asleep);
    assert_eq!(d.create(&s, KEY), Err(Invalid::State.into()));
    assert_eq!(s.with_device(|m, _| m.power_requests()), (2, 0));
    s.with_device(|m, _| m.inject(Inject::None));
    s.run(d.wake(&s, |_| {})).unwrap();
    s.run(d.stop(&s, &p)).unwrap();
    assert_eq!(s.with_device(|m, _| m.power_requests()), (0, 0));
}

#[test]
fn stale_d3_ack_cannot_complete_a_new_suspend() {
    for mechanism in [Features::MAILBOX, Features::NONE] {
        let mut flows = [Flow::EMPTY; 1];
        let mut slots = [Slot::EMPTY; 4];
        let c = ModelConfig {
            features: ModelConfig::default().features | mechanism,
            ..ModelConfig::default()
        };
        let (s, mut d, p) = running(c, Wake::InBand, &mut flows, &mut slots);
        let stale = Mailbox::D3_ACK | Mailbox::SLEEP;
        s.with_device(|m, cx| {
            m.indicate(cx, stale.0);
            m.inject(Inject::Sleep);
        });
        let mut notified = Vec::new();
        let result = s
            .run_within(ms(1), d.suspend(&s, |c| notified.push(c)))
            .expect("bounded");
        assert!(matches!(
            result,
            Err(Error::Timeout {
                waiting_for: Wait::Sleep,
                ..
            })
        ));
        assert_eq!(notified, [Completion::Mailbox(stale)]);
        assert_eq!(d.power(), Power::Active);
        assert_eq!(d.controller().state(), State::Suspending);
        assert_eq!(s.with_device(|m, _| m.mailbox.clone()), [4, 1]);
        s.run(d.stop(&s, &p)).unwrap();
    }
}

#[test]
fn unannounced_restart_blocks_power_doorbells() {
    for mechanism in [Features::MAILBOX, Features::NONE] {
        for runtime in [true, false] {
            let mut flows = [Flow::EMPTY; 1];
            let mut slots = [Slot::EMPTY; 4];
            let c = ModelConfig {
                features: ModelConfig::default().features | mechanism,
                ..ModelConfig::default()
            };
            let (s, mut d, p) = running(c, Wake::InBand, &mut flows, &mut slots);
            s.with_device(|m, _| m.republish());
            let result = if runtime {
                s.run(d.allow_sleep(&s))
            } else {
                s.run(d.suspend(&s, |_| {}))
            };
            assert_eq!(result, Err(Fault::Restart.into()));
            assert_eq!(d.power(), Power::Halted);
            assert!(s.with_device(|m, _| m.mailbox.is_empty()));
            s.run(d.stop(&s, &p)).unwrap();
        }
    }
}

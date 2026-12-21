//! Watchdog restart with PCU, active ACPM queues and sensor rail delays.
mod common;
use common::{Aoc, IPC};
use google_aoc::{
    Controller, Error, Fault, Image, Invalid, State, Wait,
    recovery::{Config, Phase},
    regs::{WATCHDOG_CONTROL, WATCHDOG_KEY, WATCHDOG_VALUE},
};
use google_aoc_model::{
    Layout, Manager, Model, image,
    pcu::{Fault as Injection, Model as Pcu},
};
use gs_acpm::Kind as Channel;
use gs_acpm_model::{CONFIG, Echo, Firmware, bind};
use hw::{Bound, Instant, Kind, exec, time::ms};
use probe::query;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
use std::pin::pin;

const CFG: Config = Config {
    ticks: 4100,
    reset: Bound::new(ms(4), ms(1)),
    sensors: 3,
    ..Config::LINUX
};

struct World {
    s: Sim<Model>,
    ctl: Aoc,
    table: Layout,
    pcu: Sim<Pcu>,
}
impl World {
    fn new(cfg: Config) -> Self {
        let table = common::layout();
        let (s, mut ctl) = common::running(&table);
        let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
        manager.state = 2;
        ctl.watchdog(&s);
        s.run(ctl.begin_restart(&s, &mut manager, cfg)).unwrap();
        assert_eq!(manager.commands, [0, 4, u32::MAX]);
        assert_eq!(manager.state, 0);
        assert_eq!(ctl.state(), State::Recovering);
        assert_eq!(ctl.recovery(), Some(Phase::Power));
        assert!(s.with_device(|m, _| m.requested));
        let pcu = Sim::new(Pcu::default(), DMA_BASE);
        Self { s, ctl, table, pcu }
    }
    fn starts(&self) -> usize {
        self.pcu.with_device(|m, _| m.starts.len())
    }
    fn run(&mut self) -> google_aoc::Result<()> {
        let clock = &self.pcu;
        clock
            .run_within(
                ms(2500),
                self.ctl.restart(
                    clock,
                    &clock.mmio(),
                    || Ok(clock.with_device(|m, _| m.take())),
                    async |_, _| Ok(true),
                ),
            )
            .expect("hung reset")
    }
}
#[test]
fn real_acpm_delivery_and_clean_signed_reload() {
    for channel in [Channel::Queue, Channel::Buffer] {
        let mut w = World::new(Config {
            sensors: 2,
            ..Config::LINUX
        });
        let mut fw = Firmware::new(Echo);
        fw.add(6, channel, 8, 4, channel == Channel::Queue);
        let acpm = Sim::new(fw, DMA_BASE);
        let mut router = bind(acpm.mmio(), CONFIG).unwrap();
        router.start(&acpm).unwrap();
        let mut port = router.channel::<4, _>(6, &acpm).unwrap();
        // Notification left by an earlier reset and a fresh, untagged event.
        acpm.with_device(|fw, _| assert!(fw.post(6, &[0x55; 4])));
        let clock = &w.pcu;
        let mut seen = vec![];
        let mut rails = vec![];
        let take = || {
            if clock.with_device(|m, _| m.take()) {
                acpm.with_device(|fw, _| assert!(fw.post(6, &[0x98; 4])));
            }
            if let Some(message) = port.take().map_err(|e| e.kind())? {
                seen.push(message.words[0]);
                return Ok(true);
            }
            Ok(false)
        };
        let set = async |index: u8, on: bool| {
            rails.push((clock.now(), index, on));
            Ok(true)
        };
        clock
            .run_within(ms(2000), w.ctl.restart(clock, &clock.mmio(), take, set))
            .unwrap()
            .unwrap();
        assert_eq!(seen, [0x55, 0x98]);
        // One stale notification is drained before the final empty probe.
        let trigger = Instant::ZERO + Config::LINUX.reset.poll;
        let off = trigger + ms(100);
        assert_eq!(
            rails,
            [
                (off, 1, false),
                (off, 0, false),
                (off + ms(150), 0, true),
                (off + ms(150), 1, true)
            ]
        );
        assert_eq!(clock.now(), off + ms(170));
        assert_eq!(w.ctl.state(), State::Restarted);
        assert_eq!(w.ctl.recovery(), None);
        assert!(w.s.with_device(|m, _| m.requested));
        clock.with_device(|m, _| {
            assert_eq!(m.starts, [(trigger, 410_000)]);
            assert_eq!(m.resets, [off]);
            assert_eq!(m.config().frequency, 4_100_000);
        });
        let trace = clock.records();
        let [key, value, trigger] = [
            (WATCHDOG_KEY.offset, 0xa55a_a55a),
            (WATCHDOG_VALUE.offset, 410_000),
            (WATCHDOG_CONTROL.offset, 0x3f),
        ]
        .map(|(offset, expected)| {
            assert_eq!(query::count_writes(&trace, offset), 1);
            query::find_write(&trace, offset, |value| value == expected).unwrap()
        });
        assert!(key < value && value < trigger);
        let raw = image(IPC as u32);
        let img = Image::parse(&raw).unwrap();
        w.s.run(w.ctl.stage(&w.s, &img)).unwrap();
        let mut fresh = Manager::loaded(&w.s, DMA_BASE, IPC, &w.table);
        w.s.run(w.ctl.start(&w.s, &mut fresh, &[])).unwrap();
        assert_eq!(w.ctl.generation(), 2);
        assert_eq!(w.ctl.state(), State::Online);
        assert!(!w.s.with_device(|m, _| m.requested));
    }
}
#[test]
fn cancelled_ack_and_both_dwells_resume_at_the_original_edges() {
    let mut w = World::new(CFG);
    let clock = &w.pcu;
    let mut ops = vec![];
    let mut cancel = |ctl: &mut Aoc| {
        let set = async |i: u8, on: bool| {
            ops.push((i, on, clock.now()));
            Ok(true)
        };
        let pcu = clock.mmio();
        assert!(
            exec::step(pin!(ctl.restart(
                clock,
                &pcu,
                || Ok(clock.with_device(|m, _| m.take())),
                set
            )))
            .is_pending()
        );
    };
    cancel(&mut w.ctl);
    assert_eq!(w.ctl.recovery(), Some(Phase::Acknowledge));
    w.ctl.watchdog(&w.s);
    assert_eq!(w.ctl.state(), State::Recovering);
    let mut manager = Manager::loaded(&w.s, DMA_BASE, IPC, &w.table);
    assert_eq!(
        w.s.run(w.ctl.stop(&w.s, &mut manager)),
        Err(Error::Invalid(Invalid::State))
    );
    let raw = image(IPC as u32);
    assert!(
        w.s.run(w.ctl.stage(&w.s, &Image::parse(&raw).unwrap()))
            .is_err()
    );
    cancel(&mut w.ctl);
    clock.advance(ms(1));
    cancel(&mut w.ctl);
    assert_eq!(w.ctl.recovery(), Some(Phase::Off));
    clock.advance(ms(149));
    cancel(&mut w.ctl);
    assert_eq!(w.ctl.recovery(), Some(Phase::Off));
    clock.advance(ms(1));
    cancel(&mut w.ctl);
    assert_eq!(w.ctl.recovery(), Some(Phase::Settle));
    clock.advance(ms(19));
    cancel(&mut w.ctl);
    assert_eq!(w.ctl.recovery(), Some(Phase::Settle));
    let off = Instant::ZERO + ms(1);
    let on = off + ms(150);
    assert_eq!(
        ops,
        [
            (2, false, off),
            (1, false, off),
            (0, false, off),
            (0, true, on),
            (1, true, on),
            (2, true, on)
        ]
    );
    w.run().unwrap();
    assert_eq!(w.pcu.now(), on + ms(20));
    assert_eq!(w.starts(), 1);
    let mut manager = Manager::loaded(&w.s, DMA_BASE, IPC, &w.table);
    w.s.run(w.ctl.stop(&w.s, &mut manager)).unwrap();
    assert_eq!(manager.commands, []);
    assert!(!w.s.with_device(|m, _| m.requested));
}
#[test]
fn timeout_does_not_replay_without_bound_and_late_ack_is_accepted() {
    let mut w = World::new(CFG);
    w.pcu.with_device(|m, _| m.inject(Some(Injection::NoEvent)));
    for _ in 0..2 {
        assert!(matches!(
            w.run(),
            Err(Error::Timeout {
                waiting_for: Wait::Reset,
                ..
            })
        ));
        assert_eq!(w.ctl.recovery(), Some(Phase::Acknowledge));
        assert_eq!(w.starts(), 3);
        assert_eq!(w.pcu.now(), Instant::ZERO + ms(12));
    }
    let clock = &w.pcu;
    clock
        .run(
            w.ctl
                .restart(clock, &clock.mmio(), || Ok(true), async |_, _| Ok(true)),
        )
        .unwrap();
    assert_eq!(w.ctl.state(), State::Restarted);
    assert_eq!(w.starts(), 3);
}
#[test]
fn delayed_ack_callback_failure_and_no_sensor_case() {
    let mut w = World::new(Config { sensors: 0, ..CFG });
    let clock = &w.pcu;
    let result = clock.run(w.ctl.restart(
        clock,
        &clock.mmio(),
        || {
            if clock.now() == Instant::ZERO {
                Ok(false)
            } else {
                Err(Kind::Gone)
            }
        },
        async |_, _| panic!("no supplies"),
    ));
    assert_eq!(result, Err(Error::Gone));
    assert_eq!(w.ctl.recovery(), Some(Phase::Acknowledge));
    clock.advance(ms(40));
    w.run().unwrap();
    assert_eq!(w.pcu.now(), Instant::ZERO + ms(61));
    assert_eq!(w.starts(), 1);
}
#[test]
fn retry_after_unverified_rail_and_cancel_inside_callback() {
    let mut w = World::new(CFG);
    let clock = &w.pcu;
    let mut log = vec![];
    let result = clock.run(w.ctl.restart(
        clock,
        &clock.mmio(),
        || Ok(clock.with_device(|m, _| m.take())),
        async |i, on| {
            log.push((i, on));
            Ok(i != 1)
        },
    ));
    assert_eq!(result, Err(Error::Device(Fault::Sensor(1))));
    assert_eq!(
        log,
        [
            (2, false),
            (1, false),
            (1, false),
            (1, false),
            (1, false),
            (1, false)
        ]
    );
    assert_eq!(w.ctl.recovery(), Some(Phase::Disable(1)));
    {
        let pcu = clock.mmio();
        let mut f = pin!(w.ctl.restart(
            clock,
            &pcu,
            || panic!("ack consumed"),
            async |i, on| {
                log.push((i, on));
                clock.sleep(ms(10)).await;
                Ok(true)
            }
        ));
        assert!(exec::step(f.as_mut()).is_pending());
    }
    assert_eq!(w.ctl.recovery(), Some(Phase::Disable(1)));
    assert_eq!(log.last(), Some(&(1, false)));
    let mut recovered = vec![];
    let result = clock.run(w.ctl.restart(
        clock,
        &clock.mmio(),
        || panic!("ack consumed"),
        async |i, on| {
            recovered.push((i, on));
            if on && i == 2 {
                Err(Kind::Device)
            } else {
                Ok(true)
            }
        },
    ));
    assert_eq!(result, Err(Error::Device(Fault::Bus(Kind::Device))));
    assert_eq!(
        recovered,
        [(1, false), (0, false), (0, true), (1, true), (2, true)]
    );
    assert_eq!(w.ctl.recovery(), Some(Phase::Enable(2)));
    w.run().unwrap();
    assert_eq!(w.starts(), 1);
    assert_eq!(w.pcu.now(), Instant::ZERO + ms(171));
}
#[test]
fn stale_channel_and_key_faults_precede_trigger() {
    let mut w = World::new(CFG);
    let clock = &w.pcu;
    let result = clock.run(
        w.ctl
            .restart(clock, &clock.mmio(), || Ok(true), async |_, _| Ok(true)),
    );
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Drain,
            ..
        })
    ));
    assert_eq!(w.starts(), 0);
    clock.with_device(|m, _| m.inject(Some(Injection::Locked)));
    assert_eq!(w.run(), Err(Error::Device(Fault::Watchdog)));
    assert_eq!(w.starts(), 0);
    w.pcu.with_device(|m, _| m.vanish());
    assert_eq!(w.run(), Err(Error::Gone));
    assert_eq!(w.starts(), 0);
}
#[test]
fn reset_setup_refuses_bad_tuning_or_manager_failure() {
    let table = common::layout();
    let (s, mut ctl) = common::running(&table);
    let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
    manager.state = 2;
    assert!(s.run(ctl.begin_restart(&s, &mut manager, CFG)).is_err());
    ctl.watchdog(&s);
    for cfg in [
        Config { attempts: 0, ..CFG },
        Config { ticks: 0, ..CFG },
        Config {
            rail_tries: 0,
            ..CFG
        },
        Config {
            reset: Bound::new(ms(1), ms(0)),
            ..CFG
        },
    ] {
        assert_eq!(
            s.run(ctl.begin_restart(&s, &mut manager, cfg)),
            Err(Error::Invalid(Invalid::Timing))
        );
    }
    assert_eq!(manager.commands, []);
    manager.reject = Some(42);
    assert!(s.run(ctl.begin_restart(&s, &mut manager, CFG)).is_err());
    assert_eq!(ctl.state(), State::Failed);
    assert_eq!(ctl.recovery(), None);
    s.run(ctl.begin_restart(&s, &mut manager, CFG)).unwrap();
    assert_eq!(ctl.recovery(), Some(Phase::Power));
}
#[test]
fn futures() {
    let h = hw::NopHal;
    let mut c = Controller::new(
        hw::testing::ZeroMmio,
        hw::dma::HostDma::new([0; 4096], DMA_BASE),
        common::fast(),
    )
    .unwrap();
    let mut p = ipc_model::Queue::new(1, 12);
    {
        let f = c.begin_restart(&h, &mut p, CFG);
        hw::testing::assert_send(&f);
        println!("begin_restart {}", size_of_val(&f));
    }
    gs_acpm_model::with_queue::<4>(|mut q| {
        let f = c.restart(
            &h,
            &hw::testing::ZeroMmio,
            || q.take().map(|m| m.is_some()).map_err(|e| e.kind()),
            async |_, _| Ok(true),
        );
        hw::testing::assert_send(&f);
        println!("restart {}", size_of_val(&f));
    });
}

#[test]
fn power_vote_deadline_limits_retries_before_any_trigger() {
    use hw::Mmio;
    let table = common::layout();
    let (s, mut ctl) = common::running(&table);
    let mut manager = Manager::loaded(&s, DMA_BASE, IPC, &table);
    s.run(ctl.stop(&s, &mut manager)).unwrap();
    assert_eq!(s.mmio().read(google_aoc::regs::STATUS), 0);
    s.with_device(|m, _| m.inject(Some(google_aoc_model::Fault::Power)));
    s.run(ctl.begin_restart(&s, &mut manager, CFG)).unwrap();
    let pcu = Sim::new(Pcu::default(), DMA_BASE);
    assert!(matches!(
        pcu.run(ctl.restart(
            &pcu,
            &pcu.mmio(),
            || panic!("no ACK until powered"),
            async |_, _| Ok(true)
        )),
        Err(Error::Timeout {
            waiting_for: Wait::Power,
            ..
        })
    ));
    assert_eq!(pcu.now(), Instant::ZERO + ms(15));
    assert_eq!(ctl.recovery(), Some(Phase::Power));
    assert_eq!(pcu.trace(), []);
}
#[test]
fn late_notification_before_rearm_avoids_another_trigger() {
    let mut w = World::new(CFG);
    let clock = &w.pcu;
    let mut checks = 0;
    let take = || {
        if clock.now() == Instant::ZERO + CFG.reset.limit {
            checks += 1;
        }
        Ok(checks == 2)
    };
    // First expiration sample sees no callback. AOC_REQ is asserted
    // again, then the late event is collected immediately before re-arm.
    clock
        .run(
            w.ctl
                .restart(clock, &clock.mmio(), take, async |_, _| Ok(true)),
        )
        .unwrap();
    assert_eq!(w.starts(), 1);
    assert_eq!(checks, 2);
    assert_eq!(clock.now(), Instant::ZERO + ms(174));
}

proptest! {
    #[test]
    fn rail_schedule(sensors in 0u8..=8,off in 0u64..=80,settle in 0u64..=40){
        let cfg=Config{sensors,off:ms(off),settle:ms(settle),..CFG};
        let mut world=World::new(cfg);
        let clock=&world.pcu;
        let mut levels=vec![];
        let take=||Ok(clock.with_device(|m,_|m.take()));
        clock.run_within(ms(200),world.ctl.restart(clock,&clock.mmio(),take,async |i,on|{
            levels.push((i,on,clock.now()));
            Ok(true)
        })).unwrap().unwrap();
        let down=Instant::ZERO+ms(1);
        let up=down+if sensors==0{ms(0)}else{ms(off)};
        let expected=(0..sensors).rev().map(|i|(i,false,down))
            .chain((0..sensors).map(|i|(i,true,up))).collect::<Vec<_>>();
        prop_assert_eq!(levels,expected);
        prop_assert_eq!(clock.now(),up+ms(settle));
    }
}

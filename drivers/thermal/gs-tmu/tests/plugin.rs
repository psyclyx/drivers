//! Firmware interactions, fault recovery and bounded hardware access.
use gs_tmu::{
    Controller, Error, Fault, Invalid, State, Trip,
    governor::{Parameter, Point, Policy, Tracing, Window},
    irq::{Layout, Monitor},
    metrics,
};
use gs_tmu_model::{Block, Fault as Inject, ModelConfig, Plugin};
use hw::{NopHal, hal::block_on};
use sim::{DMA_BASE, Sim};
const H: NopHal = NopHal;
fn run<F: core::future::Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected wait"))
}
fn setup() -> (Controller, Plugin) {
    let mut p = Controller::new(2).unwrap();
    let mut fw = Plugin::new(2);
    let caps = run(p.start(&mut fw, &H)).unwrap();
    assert!(caps.divider && caps.interrupts);
    (p, fw)
}
#[test]
fn zone_trips() {
    let (mut p, mut fw) = setup();
    let mut trips = [None; 8];
    trips[2] = Some(Trip {
        threshold: 80,
        hysteresis: 4,
        interrupt: true,
    });
    trips[4] = Some(Trip {
        threshold: 90,
        hysteresis: 0,
        interrupt: false,
    });
    trips[7] = Some(Trip {
        threshold: 99,
        hysteresis: 2,
        interrupt: true,
    });
    run(async {
        let mut z = p.zone(&mut fw, &H, 1).unwrap();
        z.configure(&trips).await.unwrap();
        z.enable(true).await.unwrap();
        z.trips_enabled(true).await.unwrap();
    });
    assert_eq!(fw.log[1], [0, 0x0001_0011, 0x0050_0000, 0x6300_005a]);
    let sensor = &mut fw.sensors[1];
    assert_eq!(sensor.hysteresis, [0, 0, 4, 0, 0, 0, 0, 2]);
    assert_eq!(sensor.mask, 0x84);
    sensor.probes = [1, 2, 3, 4, 5, 6, 7];
    sensor.status = 0x81;
    for v in [80, 79, 81, 76, 100] {
        sensor.sample(v);
    }
    assert_eq!(sensor.pending, 0x84);
    assert_eq!(sensor.counts[2], 2);
    assert_eq!(sensor.counts[7], 1);
    fw.fail = Some((fw.log.len(), 4));
    assert_eq!(
        run(p.zone(&mut fw, &H, 1).unwrap().service()),
        Err(Error::Device(Fault::Status(4)))
    );
    assert_eq!(fw.sensors[1].pending, 0x84);
    run(async {
        let mut z = p.zone(&mut fw, &H, 1).unwrap();
        let t = z.service().await.unwrap();
        assert_eq!(t.millicelsius(), 100_000);
        assert_eq!(t.probes, [1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(t.status, 0x81);
        z.emulate(48).await.unwrap();
        assert_eq!(z.temperature().await.unwrap().celsius, 48);
        assert_eq!(z.trip_count(2).await, Ok(2));
        z.reset_counters().await.unwrap();
        assert_eq!(z.trip_count(2).await, Ok(0));
    });
    assert_eq!(fw.sensors[1].pending, 0);
    assert_eq!(fw.sensors[0].mask, 0);
}
#[test]
fn lifecycle() {
    let (mut p, mut fw) = setup();
    assert!(matches!(
        p.zone(&mut fw, &H, 2),
        Err(Error::Invalid(Invalid::Zone))
    ));
    fw.wake = 1 << 52;
    for call in [false, true] {
        run(p.suspend(&mut fw, &H, call)).unwrap();
        assert_eq!(p.state(), State::Suspended);
        assert!(fw.suspended);
        assert!(p.zone(&mut fw, &H, 0).is_err());
        assert_eq!(run(p.resume(&mut fw, &H)), Ok(1 << 52));
    }
    run(p.stop(&mut fw, &H)).unwrap();
    assert_eq!(p.state(), State::Stopped);
    fw.gone = true;
    assert_eq!(run(p.start(&mut fw, &H)), Err(Error::Gone));
    assert_eq!(p.state(), State::Failed);
    fw.gone = false;
    assert!(run(p.start(&mut fw, &H)).is_ok());
}
#[test]
fn snapshots() {
    let (mut p, mut fw) = setup();
    let sensor = &mut fw.sensors[0];
    sensor.ticks = [0x1234_5678_ffff_ffff, 2, 1, 0, 0, 0, 0, 0, 0];
    sensor.extremes = [(98, 1 << 44), (35, 1234)];
    let mut z = p.zone(&mut fw, &H, 0).unwrap();
    assert!(run(z.set_buckets(&[82, 80])).is_err());
    run(z.set_buckets(&[47, 80])).unwrap();
    let mut limits = [0; 8];
    assert_eq!(run(z.buckets(&mut limits)), Ok(2));
    assert_eq!(&limits[..2], &[47, 80]);
    let stats = run(z.residency()).unwrap();
    assert_eq!(stats.ticks, fw.sensors[0].ticks);
    assert_eq!(stats.buckets, 3);
    assert_eq!(stats.maximum.celsius, 98);
    assert_eq!(stats.maximum.timestamp, 1 << 44);
    assert_eq!(stats.minimum.celsius, 35);
    assert_eq!(metrics::duration(6).as_nanos(), 122);
    assert!(metrics::duration(u64::MAX).as_nanos() > u128::from(u64::MAX));
    assert!(!fw.sensors[0].frozen);
    fw.sensors[0].limits = 9;
    assert_eq!(
        run(p.zone(&mut fw, &H, 0).unwrap().residency()),
        Err(Error::Device(Fault::Count(9)))
    );
}
#[test]
fn snapshot_failure_at_each_command() {
    // Count, sample, start, three buckets, maximum, minimum and end.
    for fail in 0..9 {
        let (mut p, mut fw) = setup();
        fw.sensors[1].limits = 2;
        fw.fail = Some((fw.log.len() + fail, 0xff));
        assert_eq!(
            run(p.zone(&mut fw, &H, 1).unwrap().residency()),
            Err(Error::Device(Fault::Status(-1)))
        );
        assert_eq!(fw.sensors[1].frozen, fail == 8);
        if fail == 8 {
            assert!(p.zone(&mut fw, &H, 1).is_err());
        }
        run(p.thaw(&mut fw, &H)).unwrap();
        assert!(!fw.sensors[1].frozen);
        run(p.zone(&mut fw, &H, 1).unwrap().residency()).unwrap();
    }
}
#[test]
fn irq_read() {
    for layout in [Layout::Zuma, Layout::Legacy] {
        let mut cfg = ModelConfig::new(layout);
        cfg.pending[0] = 0x10;
        cfg.pending[3] = 0x20;
        cfg.pending[8] = 0x0002_0000;
        cfg.pending[15] = 0x10;
        let s = Sim::new(Block::new(cfg), DMA_BASE);
        assert!(s.irq_asserted());
        assert_eq!(s.with_device(|dev, _| dev.config()), cfg);
        let monitor = Monitor::new(s.mmio(), layout);
        let event = monitor.pending(0x8101).unwrap();
        assert_eq!(event.probes, 0x8101);
        assert_eq!(event.rising(), 16);
        assert_eq!(event.bits, 0x0002_0010);
        assert_eq!(monitor.pending(0x10).unwrap().bits, 0);
        assert!(monitor.pending(0).is_err());
        s.with_device(|block, _| block.inject(Some(Inject::Unreadable(0x100))));
        assert_eq!(monitor.pending(0x8101), Err(Error::Gone));
        assert_eq!(monitor.pending(8).unwrap().bits, 0x20);
        s.with_device(|block, _| block.inject(None));
        assert_eq!(monitor.pending(0x8101).unwrap(), event);
        s.with_device(|block, _| block.vanish());
        assert!(!s.irq_asserted());
        assert_eq!(monitor.pending(8), Err(Error::Gone));
    }
}
#[test]
fn policy_and_registers() {
    let (mut p, mut fw) = setup();
    fw.sensors[0].frequency = 0xcafe_1234;
    let policy = Policy {
        control: 5,
        switch: None,
        irq_gain: 18,
        timer_gain: 19,
        integral_threshold: 250,
        enabled: true,
        mpmm: false,
    };
    let window = Window {
        interval_ms: 37,
        pressure_ms: 812,
    };
    run(async {
        p.window(&mut fw, &H, window).await.unwrap();
        p.trace(&mut fw, &H, Tracing::Bulk).await.unwrap();
        p.set_register(&mut fw, &H, 1, 0x124, 0x89ab_cdef)
            .await
            .unwrap();
        assert_eq!(p.register(&mut fw, &H, 1, 0x124).await, Ok(0x89ab_cdef));
        assert_eq!(p.register(&mut fw, &H, 0, 0x124).await, Ok(0));
        assert!(p.register(&mut fw, &H, 0, 0x125).await.is_err());
        let mut z = p.zone(&mut fw, &H, 0).unwrap();
        z.policy(policy).await.unwrap();
        assert_eq!(z.frequency().await, Ok(0xcafe_1234));
        z.set_window(window).await.unwrap();
        assert_eq!(z.window().await, Ok(window));
        z.set_parameter(Parameter::Limit, 0xffff_1234)
            .await
            .unwrap();
        assert_eq!(z.parameter(Parameter::Limit).await, Ok(0xffff_1234));
        z.set_power(3, -250).await.unwrap();
        assert_eq!(z.power(3).await, Ok(-250));
        let point = Point {
            temperature: 93_000,
            state: 6,
        };
        z.set_point(0, point).await.unwrap();
        assert_eq!(z.point(0).await, Ok(point));
        z.powered(true).await.unwrap();
        z.step(2).await.unwrap();
        z.mpmm(20, 30, 1).await.unwrap();
    });
    assert_eq!(fw.log[3], [0, 0x1ff, 0xcdef_0124, 0x89ab]);
    assert_eq!(fw.sensors[0].policy, 0x0000_01fa_1312_ff05);
}
#[test]
fn mailbox() {
    let mut fw = gs_acpm_model::Firmware::new(Plugin::new(4));
    fw.add(5, gs_acpm::Kind::Queue, 8, 4, true);
    fw.service.sensors[3].sample(45);
    let s = Sim::new(fw, DMA_BASE);
    let mut ipc = gs_acpm_model::bind(s.mmio(), gs_acpm_model::CONFIG).unwrap();
    ipc.start(&s).unwrap();
    let mut ch = ipc.channel::<4, _>(5, &s).unwrap();
    let mut p = Controller::new(4).unwrap();
    s.run(p.start(&mut ch, &s)).unwrap();
    let mut z = p.zone(&mut ch, &s, 3).unwrap();
    assert_eq!(s.run(z.temperature()).unwrap().celsius, 45);
    s.run(z.set_buckets(&[25, 32, 46])).unwrap();
    assert_eq!(s.run(z.residency()).unwrap().buckets, 4);
    s.run(p.stop(&mut ch, &s)).unwrap();
    ipc.stop(&s).unwrap();
}
#[test]
fn futures() {
    gs_acpm_model::with_queue::<4>(|mut b| {
        let mut p = Controller::new(1).unwrap();
        let mut device = Plugin::new(1);
        {
            let f = p.start(&mut b, &H);
            hw::testing::assert_send(&f);
            println!("init {}", size_of_val(&f));
        }
        run(p.start(&mut device, &H)).unwrap();
        let mut z = p.zone(&mut b, &H, 0).unwrap();
        {
            let f = z.mpmm(1, 2, 3);
            hw::testing::assert_send(&f);
            println!("mpmm {}", size_of_val(&f));
        }
        {
            let f = z.retune([0; 8]);
            hw::testing::assert_send(&f);
            println!("retune {}", size_of_val(&f));
        }
        {
            let f = z.service();
            hw::testing::assert_send(&f);
            println!("service {}", size_of_val(&f));
        }
        {
            let f = z.residency();
            hw::testing::assert_send(&f);
            println!("residency {}", size_of_val(&f));
        }
        {
            let f = p.stop(&mut b, &H);
            hw::testing::assert_send(&f);
            println!("stop {}", size_of_val(&f));
        }
    });
}

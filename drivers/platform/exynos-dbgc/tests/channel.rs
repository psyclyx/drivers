//! Control and plugin channels, IRQ delivery and cancellation.
use exynos_dbgc::{
    Channel, Controller, Error, Fault, Half, Invalid, Mode, Notice, Plugin, Power, State, Wait,
    plugins::{Cause, Detector, ELD, Lockup, S2D, Scan, Setting},
    wire::{MANUAL, ONE_WAY, WORDS},
};
use exynos_dbgc_model::{CONFIG, Firmware, Injection, ModelConfig, Plugins};
use hw::{
    Bound, NopHal, Reg,
    testing::ZeroMmio,
    time::{ms, us},
};
use ipc::Rpc;
use proptest::prelude::*;
use sim::{DMA_BASE, Sim, SimMmio};
type World = Sim<Firmware>;
type Host = Controller<SimMmio<Firmware>>;
fn setup(half: Half) -> (World, Host) {
    let s = Sim::new(
        Firmware::new(
            ModelConfig {
                half,
                ..ModelConfig::default()
            },
            Plugins::default(),
        ),
        DMA_BASE,
    );
    let mut cfg = CONFIG;
    cfg.half = half;
    cfg.timeouts.poll = Bound::new(us(50), us(10));
    cfg.timeouts.irq = cfg.timeouts.poll;
    cfg.timeouts.space = cfg.timeouts.poll;
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    (s, c)
}
fn open(s: &World, c: &mut Host, p: Plugin) -> Channel {
    s.run(c.open(s, p)).unwrap()
}
#[test]
fn allocation() {
    let (s, mut c) = setup(Half::Low);
    let a = open(&s, &mut c, ELD);
    assert_eq!((a.index(), a.start(), a.words()), (1, 20, 4));
    let b = open(&s, &mut c, S2D);
    assert_eq!((b.index(), b.start()), (2, 24));
    s.with_device(|d, _| {
        assert_eq!(d.assigned(), 2);
        assert_eq!(d.requests[0].frame, [3, 0, 0, 0]);
        assert_eq!(d.requests[1].frame, [ONE_WAY | 0xb002, 0, 0, 0]);
        assert_eq!(d.requests[2].frame, [MANUAL | 6, 0x0044_4c45, 0, 0]);
        assert_eq!(d.requests[3].frame, [MANUAL | 1, 4, 0x0044_4c45, 0]);
    });
    assert_eq!(s.run(c.open(&s, S2D)), Err(Error::Invalid(Invalid::Plugin)));
    s.run(c.close(&s, a)).unwrap();
    let next = open(&s, &mut c, ELD);
    assert_eq!(next.index(), a.index());
    assert_ne!(next, a);
    assert_eq!(c.pending(a), Err(Error::Invalid(Invalid::Channel)));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|d, _| assert_eq!(d.assigned(), 0));
    s.run(c.start(&s)).unwrap();
    assert_ne!(open(&s, &mut c, ELD), next);
}
#[test]
fn cancel_control() {
    let s = Sim::new(
        Firmware::new(
            ModelConfig {
                latency: us(40),
                ..ModelConfig::default()
            },
            Plugins::default(),
        ),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), CONFIG).unwrap();
    assert_eq!(s.run_within(us(5), c.start(&s)), None);
    assert_eq!(c.state(), State::Starting);
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.run_within(us(50), c.open(&s, ELD)), None);
    assert_eq!(s.run(c.open(&s, S2D)), Err(Error::Invalid(Invalid::Busy)));
    let ch = open(&s, &mut c, ELD);
    assert_eq!(s.run_within(us(3), c.close(&s, ch)), None);
    assert_eq!(
        c.submit(&s, ch, Mode::Polling, &[1, 0, 0, 0]),
        Err(Error::Invalid(Invalid::Channel))
    );
    s.run(c.stop(&s)).unwrap();
    s.with_device(|d, _| assert_eq!(d.requests.len(), 5));
}
#[test]
fn timeout_blocks_reuse() {
    let (s, mut c) = setup(Half::Low);
    let ch = open(&s, &mut c, ELD);
    s.with_device(|d, _| d.inject(Injection::Delay(us(80))));
    let frame = [0, 1, 0, 0];
    let rc = s.run(c.port::<_, 4>(&s, ch).unwrap().call(&s, frame));
    assert!(matches!(
        rc,
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    let pending = c.pending(ch).unwrap().unwrap();
    assert_eq!(s.run(c.close(&s, ch)), Err(Error::Invalid(Invalid::Busy)));
    assert_eq!(
        s.run(c.port::<_, 4>(&s, ch).unwrap().call(&s, frame)),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(s.run(c.finish(&s, pending)).unwrap().service(), Ok(frame));
    assert_eq!(
        c.poll(&s, &s, pending),
        Err(Error::Invalid(Invalid::Ticket))
    );
    assert_eq!(
        s.run(c.port::<_, 4>(&s, ch).unwrap().call(&s, [1, 0, 0, 0])),
        Ok([1, 1, 0, 0])
    );
}
#[test]
fn simultaneous() {
    let (s, mut c) = setup(Half::High);
    let a = open(&s, &mut c, ELD);
    let b = open(&s, &mut c, S2D);
    s.with_device(|d, _| d.inject(Injection::Delay(us(20))));
    let first = c
        .submit(&s, a, Mode::Interrupt, &[3, 9, 0, 0])
        .unwrap()
        .unwrap();
    let second = c
        .submit(&s, b, Mode::Interrupt, &[3, 1, 0])
        .unwrap()
        .unwrap();
    assert!(s.irq_asserted());
    let irq = c.irq_handle();
    let reply = irq.take_irq().unwrap().unwrap();
    assert_eq!(reply.channel, b);
    c.on_irq(&s, reply).unwrap();
    assert_eq!(c.on_irq(&s, reply), Err(Error::Device(Fault::Event)));
    assert_eq!(c.poll(&s, &s, first), Ok(None));
    assert!(c.poll(&s, &s, second).unwrap().is_some());
    s.advance(us(20));
    c.on_irq(&s, irq.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!(s.run(c.finish(&s, first)).unwrap().command(), 3);
    assert_eq!(irq.take_irq(), Ok(None));
    s.with_device(|d, _| {
        assert_eq!(d.service.warnings, 9);
        assert!(d.service.scan);
    });
}
#[test]
fn notices_and_reuse() {
    let (s, mut c) = setup(Half::High);
    let a = open(&s, &mut c, ELD);
    let irq = c.irq_handle();
    s.with_device(|d, _| d.notify(a.index(), &[10, 5, u32::MAX, 0]));
    assert_eq!(s.run(c.close(&s, a)), Err(Error::Invalid(Invalid::Notice)));
    let event = irq.take_irq().unwrap().unwrap();
    c.on_irq(&s, event).unwrap();
    assert_eq!(s.run(c.close(&s, a)), Err(Error::Invalid(Invalid::Notice)));
    assert_eq!(
        Lockup::parse(c.notice(a).unwrap().unwrap()),
        Some(Lockup {
            cause: Cause::Hardware,
            cpu: 5,
            counter: u32::MAX
        })
    );
    s.run(c.close(&s, a)).unwrap();
    let _new = open(&s, &mut c, ELD);
    assert_eq!(c.on_irq(&s, event), Err(Error::Invalid(Invalid::Channel)));
}
#[test]
fn commands() {
    let (s, mut c) = setup(Half::Low);
    let detector = open(&s, &mut c, ELD);
    let scan = open(&s, &mut c, S2D);
    for op in [
        Detector::Initialize {
            interval: 20,
            warnings: 4,
            online: 3,
        },
        Detector::Interval(50),
        Detector::Warnings(8),
        Detector::Limit(20),
        Detector::Counter {
            cpu: 1,
            counter: Some(2),
        },
        Detector::Online { cpu: 1, on: false },
        Detector::Online { cpu: 2, on: true },
        Detector::Enable(true),
    ] {
        assert_eq!(s.run(c.detector(&s, detector, op)), Ok(None));
    }
    assert_eq!(
        s.run(c.detector(&s, detector, Detector::Enabled)),
        Ok(Some(true))
    );
    s.with_device(|d, _| {
        let p = &d.service;
        assert_eq!(
            (p.interval, p.warnings, p.limit, p.online, p.counters[1]),
            (50, 8, 20, 5, Some(2))
        );
    });
    for op in [
        Scan::Enable(true),
        Scan::All(false),
        Scan::OmitRegisters(true),
        Scan::Block {
            index: 63,
            enabled: true,
        },
    ] {
        assert_eq!(s.run(c.scan(&s, scan, op)), Ok(Setting::Applied));
    }
    assert_eq!(
        s.run(c.scan(&s, scan, Scan::Blocks)),
        Ok(Setting::Blocks(1 << 63))
    );
    assert_eq!(
        s.run(c.scan(&s, scan, Scan::Enabled)),
        Ok(Setting::Flag(true))
    );
    assert_eq!(
        s.run(c.scan(&s, scan, Scan::RegistersOmitted)),
        Ok(Setting::Flag(true))
    );
    assert_eq!(
        s.run(c.scan(&s, detector, Scan::Enabled)),
        Err(Error::Invalid(Invalid::Plugin))
    );
    s.run(c.request(&s, detector, Mode::OneWay, &[0, 0, 0, 0]))
        .unwrap();
    assert_eq!(
        s.run(c.detector(&s, detector, Detector::Enabled)),
        Ok(Some(false))
    );
}
#[test]
fn assignments() {
    for invalid in [
        [4, 20, 0],
        [4, 20, 8],
        [3, 20, 1],
        [4, 15, 1],
        [4, 19, 1],
        [4, 990, 1],
        [4, u32::MAX, 1],
    ] {
        let (s, mut c) = setup(Half::Low);
        s.with_device(|d, _| d.inject(Injection::Assignment(invalid)));
        assert_eq!(
            s.run(c.open(&s, ELD)),
            Err(Error::Device(Fault::Assignment))
        );
        assert_eq!(c.state(), State::Failed);
    }
    for invalid in [[3, 23, 2], [3, 25, 1]] {
        let (s, mut c) = setup(Half::Low);
        open(&s, &mut c, ELD);
        s.with_device(|d, _| d.inject(Injection::Assignment(invalid)));
        assert_eq!(
            s.run(c.open(&s, S2D)),
            Err(Error::Device(Fault::Assignment))
        );
    }
}
#[test]
fn faults() {
    let (s, mut c) = setup(Half::Low);
    let absent = Plugin {
        name: *b"NUL\0",
        words: 3,
    };
    assert!(matches!(
        s.run(c.open(&s, absent)),
        Err(Error::Device(Fault::Rejected(_)))
    ));
    let ch = open(&s, &mut c, ELD);
    s.with_device(|d, _| d.inject(Injection::Corrupt));
    assert!(matches!(
        s.run(c.request(&s, ch, Mode::Polling, &[1, 0, 0, 0])),
        Err(Error::Device(Fault::Reply(_)))
    ));
    s.with_device(|d, _| d.inject(Injection::Reject));
    assert!(matches!(
        s.run(c.request(&s, ch, Mode::Interrupt, &[2, 8, 0, 0])),
        Err(Error::Device(Fault::Rejected(_)))
    ));
    s.with_device(|d, _| d.inject(Injection::Drop));
    assert!(matches!(
        s.run(c.request(&s, ch, Mode::Interrupt, &[2, 9, 0, 0])),
        Err(Error::Timeout { .. })
    ));
    s.with_device(|d, _| d.vanish());
    assert_eq!(
        s.run(c.finish(&s, c.pending(ch).unwrap().unwrap())),
        Err(Error::Gone)
    );
}
#[test]
fn restart() {
    use exynos_pmu::Controller as Pmu;
    use exynos_pmu_model::{Firmware as Peer, PmuModel};
    let (s, mut c) = setup(Half::Low);
    let ch = open(&s, &mut c, ELD);
    let irq = c.irq_handle();
    s.with_device(|d, _| d.boot());
    c.on_irq(&s, irq.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!(c.framework_notice(), Some(Notice::Boot));
    s.with_device(|d, _| d.notify(0, &[5, 1, 2, 3]));
    c.on_irq(&s, irq.take_irq().unwrap().unwrap()).unwrap();
    assert_eq!(c.framework_notice(), Some(Notice::Exception([1, 2, 3])));
    assert_eq!(c.state(), State::Failed);
    let power = Power {
        control: Reg::new(0x3080),
        status: Reg::new(0x3084),
    };
    let hw = Sim::new(PmuModel::default(), DMA_BASE);
    let mut p = Pmu::new(hw.mmio(), Peer(&hw), exynos_pmu_model::CONFIG);
    assert_eq!(
        s.run(c.recover(&s, &mut p, power)),
        Err(Error::Device(Fault::Reset))
    );
    hw.with_device(|d, _| d.set(power.status, 1));
    assert_eq!(s.run_within(ms(2), c.recover(&s, &mut p, power)), None);
    assert_eq!(c.state(), State::Reset);
    s.with_device(|d, _| d.reset());
    s.run(c.recover(&s, &mut p, power)).unwrap();
    assert_eq!(c.state(), State::Attached);
    assert_eq!(c.pending(ch), Err(Error::Invalid(Invalid::Channel)));
    s.run(c.start(&s)).unwrap();
    assert_ne!(open(&s, &mut c, ELD), ch);
}
#[test]
fn stall() {
    let (s, mut c) = setup(Half::Low);
    let ch = open(&s, &mut c, S2D);
    s.with_device(|d, _| d.inject(Injection::Stall));
    assert!(matches!(
        s.run(c.request(&s, ch, Mode::OneWay, &[3, 1, 0])),
        Err(Error::Timeout {
            waiting_for: Wait::Consumed,
            ..
        })
    ));
}
#[test]
fn futures() {
    let mut c = Controller::new(ZeroMmio, CONFIG).unwrap();
    let (s, mut provider) = setup(Half::Low);
    let ch = open(&s, &mut provider, ELD);
    let h = NopHal;
    {
        let f = c.sjtag_status(&h);
        hw::testing::assert_send(&f);
        println!("sjtag_status {}", size_of_val(&f));
    }
    {
        let word = hw::dma::HostDma::new([0; 4], DMA_BASE);
        let f = c.sjtag_time(&h, &word);
        hw::testing::assert_send(&f);
        println!("sjtag_time {}", size_of_val(&f));
    }
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.open(&h, ELD);
        hw::testing::assert_send(&f);
        println!("open {}", size_of_val(&f));
    }
    {
        let f = c.request(&h, ch, Mode::Polling, &[0; 4]);
        hw::testing::assert_send(&f);
        println!("request {}", size_of_val(&f));
    }
    {
        let f = c.detector(&h, ch, Detector::Enable(true));
        hw::testing::assert_send(&f);
        println!("detector {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn plugin(words in any::<u8>(),name in any::<[u8;4]>()){
        let plugin=Plugin{words,name};
        prop_assert_eq!(plugin.valid(),name[0]!=0&&name!=*b"FRM\0"&&(1..=WORDS).contains(&usize::from(words)));
    }
    #[test]
    fn commands_are_bounded(index in any::<u8>(),value in any::<bool>(),counter in any::<Option<u8>>()){
        let cmd=Scan::Block{index,enabled:value};
        prop_assert_eq!(cmd.frame().ok(),(index<64).then_some([5,u32::from(value),u32::from(index)]));
        let frame=Detector::Counter{cpu:index,counter}.frame();
        prop_assert_eq!(frame.is_ok(),index<32);
    }
    #[test]
    fn flags(cmd in any::<u16>()){
        prop_assert_eq!(Mode::Interrupt.header(cmd),u32::from(cmd));
        prop_assert_eq!(Mode::OneWay.header(cmd),0x0040_0000|u32::from(cmd));
        prop_assert_eq!(Mode::Polling.header(cmd),0x0020_0000|u32::from(cmd));
    }
}

#[test]
fn debug_timer_resume_is_bound_to_the_same_exchange_area() {
    use hw::DmaBuffer;
    let (s, mut c) = setup(Half::High);
    let timer = s.alloc(4, 4);
    let other = s.alloc(4, 4);
    let invalid = s.alloc(8, 4);
    s.with_device(|d, _| {
        d.sjtag = Some(exynos_dbgc_model::Sjtag {
            status: 0x10,
            ticks: 25,
            timer: timer.bus_addr(),
        });
        d.inject(Injection::Delay(us(35)));
    });
    assert_eq!(
        s.run(c.sjtag_time(&s, &invalid)),
        Err(Error::Invalid(Invalid::Config))
    );
    assert_eq!(s.run_within(us(5), c.sjtag_time(&s, &timer)), None);
    assert_eq!(
        s.run(c.sjtag_time(&s, &other)),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(
        s.run(c.sjtag_status(&s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(s.run(c.stop(&s)), Err(Error::Invalid(Invalid::Busy)));
    let report = s.run(c.sjtag_time(&s, &timer)).unwrap();
    assert_eq!(report.status.access(), gsa::sjtag::Access::Locked);
    assert_eq!(report.ticks, 25);
    assert_eq!(report.consent, None);
    s.with_device(|d, _| {
        assert_eq!(d.requests.len(), 3);
        assert_eq!(d.requests[2].frame, [0x1020_cd07, 0, 0, 0]);
        d.sjtag.as_mut().unwrap().status = 0x3000_0110;
    });
    assert_eq!(
        s.run(c.sjtag_time(&s, &timer)),
        Err(Error::Device(Fault::Sjtag(0x3000_0110)))
    );
    s.with_device(|d, _| d.sjtag.as_mut().unwrap().status = 0x110);
    assert_eq!(s.run(c.sjtag_status(&s)).unwrap().raw(), 0x110);
    s.with_device(|d, _| assert_eq!(d.requests.last().unwrap().frame, [0x1020_cd06, 0, 0, 0]));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(
        s.run(c.sjtag_status(&s)),
        Err(Error::Invalid(Invalid::State))
    );
}

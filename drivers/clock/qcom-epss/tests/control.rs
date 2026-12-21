//! Firmware geometry, throttling and vote ordering.
use clock::{Demand, Manager, Provider};
use hw::{Mmio, testing::ZeroMmio, time::us};
use proptest::prelude::*;
use qcom_epss::{
    Config, Controller, Error, Fault, Invalid, L3, Limit, State, Target, Unsupported,
    ctrl::extend_cycles,
    regs::{REG_INTR_STATUS, REG_PERF_STATE},
};
use qcom_epss_model::{INPUTS, Injection, Model, ModelConfig, PDMEM, SDPM};
use sim::{DMA_BASE, Sim, SimMmio};

fn running() -> (Sim<Model>, Controller<SimMmio<Model>>) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::holi(INPUTS, 6));
    c.start(&s).unwrap();
    (s, c)
}
#[test]
fn tables_keep_different_core_counts() {
    let mut cfg = ModelConfig::default();
    cfg.lut[3..].fill((1 << 30) | (1 << 16) | 0x50);
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let mut c = Controller::new(s.mmio(), Config::holi(INPUTS, 6));
    c.start(&s).unwrap();
    let t = c.table().unwrap().points();
    assert_eq!(t.len(), 4);
    assert_eq!(t[2].hz, t[3].hz);
    assert!(t[3].boost);
    assert_eq!(t[2].uv, 910_000);
    assert_eq!(t[0].hz, 300_000_000);
    assert_eq!(c.set_index(3, false), Err(Error::Invalid(Invalid::Boost)));
    assert_eq!(c.set_index(4, true), Err(Error::Invalid(Invalid::Index(4))));
    assert!(s.with_device(|d, _| d.writes.is_empty()));
    c.set_index(3, true).unwrap();
    assert_eq!(c.requested().unwrap().index, 3);
    let mut l = L3::new(s.mmio(), INPUTS);
    l.start(&s).unwrap();
    assert_eq!(l.table().unwrap().points().len(), 3);
}
#[test]
fn mirrors_order_and_restore() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let m = s.mmio();
    let mut c = Controller::with_support(
        m.window(0),
        Some(m.window(PDMEM)),
        [m.window(SDPM)],
        Config::holi(INPUTS, 6),
    );
    assert_eq!(c.requested(), Err(Error::Invalid(Invalid::State)));
    c.start(&s).unwrap();
    assert_eq!(c.start(&s), Err(Error::Invalid(Invalid::State)));
    c.set(900_000_000, false).unwrap();
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    let r = REG_PERF_STATE.offset;
    s.with_device(|d, _| {
        assert_eq!(
            d.writes,
            [
                (PDMEM, 2),
                (SDPM, 1536),
                (r, 2),
                (PDMEM, 1),
                (r, 1),
                (SDPM, 768)
            ]
        );
    });
}
#[test]
fn geometry_and_firmware() {
    let mut cfg = Config::holi(INPUTS, 6);
    let start = |mc, cfg| {
        let s = Sim::new(Model::new(mc), DMA_BASE);
        let mut c = Controller::new(s.mmio(), cfg);
        let res = c.start(&s);
        if res.is_err() {
            assert_eq!(c.state(), State::Failed);
        }
        res
    };
    let off = ModelConfig {
        enabled: false,
        ..ModelConfig::default()
    };
    start(off, cfg).unwrap();
    cfg.check_enable = true;
    assert_eq!(
        start(off, cfg),
        Err(Error::Unsupported(Unsupported::Disabled))
    );
    let mc = ModelConfig::default();
    let mut broken = mc;
    broken.lut[2] = broken.lut[0];
    assert_eq!(start(broken, cfg), Err(Error::Device(Fault::Table(2))));
    broken = mc;
    broken.volts[1] = 0;
    assert_eq!(start(broken, cfg), Err(Error::Device(Fault::Table(1))));
    assert_eq!(
        start(ModelConfig { boot: 12, ..mc }, cfg),
        Err(Error::Device(Fault::Index(12)))
    );
    for cfg in [
        Config { rows: 0, ..cfg },
        Config { rows: 41, ..cfg },
        Config { cores: 8, ..cfg },
        Config { cores: 0, ..cfg },
    ] {
        assert_eq!(start(mc, cfg), Err(Error::Invalid(Invalid::Config)));
    }
}
#[test]
fn limited_until_hardware_reaches_vote() {
    let (s, mut c) = running();
    let irq = c.irq_handle();
    s.with_device(|d, cx| d.inject(cx, Injection::Status(2)));
    assert_eq!(c.on_irq(irq.take_irq().unwrap()), Ok(Limit::Clear));
    s.with_device(|d, cx| d.inject(cx, Injection::Limit(Some(20))));
    assert!(s.irq_asserted());
    assert_eq!(
        c.on_irq(irq.take_irq().unwrap()),
        Ok(Limit::Capped(384_000_000))
    );
    s.advance(Limit::POLL);
    assert_eq!(c.poll_limit(), Ok(Limit::Capped(384_000_000)));
    assert!(s.irq_asserted());
    c.set(0, false).unwrap();
    assert_eq!(c.poll_limit(), Ok(Limit::Restored));
    assert!(!s.irq_asserted());
    assert_eq!(s.mmio().read(REG_INTR_STATUS), 2);
}
#[test]
fn cycle_wrap_and_absence() {
    let (s, mut c) = running();
    s.with_device(|d, cx| d.inject(cx, Injection::Cycle(1, u32::MAX)));
    assert_eq!(c.cycles(0), Ok(u64::from(u32::MAX)));
    s.advance(us(1));
    assert_eq!(c.cycles(0), Ok(u64::from(u32::MAX) + 768));
    assert_eq!(c.cycles(5), Ok(768));
    assert_eq!(c.cycles(6), Err(Error::Invalid(Invalid::Core(6))));
    s.with_device(|d, _| d.vanish());
    assert_eq!(c.cycles(0), Err(Error::Gone));
    assert_eq!(c.irq_handle().take_irq(), Err(Error::Gone));
}
#[test]
fn shared_counter_tracks_frequency() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = Controller::new(
        s.mmio(),
        Config {
            per_core: false,
            ..Config::holi(INPUTS, 6)
        },
    );
    c.start(&s).unwrap();
    s.advance(us(10));
    c.set(0, false).unwrap();
    assert_eq!(c.cycles(2), Ok(7680));
    s.advance(us(10));
    assert_eq!(c.cycles(4), Ok(10_680));
}
#[test]
fn unavailable_and_denied_votes() {
    let (s, mut c) = running();
    let hz = 1_600_000_000;
    assert_eq!(
        c.set(hz, false),
        Err(Error::Unsupported(Unsupported::Rate(hz)))
    );
    assert!(s.with_device(|d, _| d.writes.is_empty()));
    assert!(c.set(hz, true).unwrap().boost);
    s.with_device(|d, cx| d.inject(cx, Injection::Locked(true)));
    assert_eq!(c.set(0, false), Err(Error::Device(Fault::Readback(3))));
}
#[test]
fn l3_peak_aggregation() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut l = L3::new(s.mmio(), INPUTS);
    l.start(&s).unwrap();
    let mut clients = Manager::<Target, 2>::new();
    let t = Target::Cpu(7);
    for (client, d, expected) in [
        (0, Demand::Rate(400_000_000), 1),
        (1, Demand::Rate(900_000_000), 2),
        (1, Demand::Off, 1),
    ] {
        s.run(clients.port(&mut l, client).request(&mut (), &s, t, d))
            .unwrap();
        assert_eq!(s.mmio().read32(0x2094), expected);
    }
    assert_eq!(
        l.vote(Target::Cpu(8), 0),
        Err(Error::Invalid(Invalid::Core(8)))
    );
    assert_eq!(
        l.vote(t, u64::MAX),
        Err(Error::Unsupported(Unsupported::Rate(u64::MAX)))
    );
    l.stop(&s).unwrap();
    assert_eq!(s.mmio().read32(0x2094), 0);
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut c = Controller::new(ZeroMmio, Config::holi(INPUTS, 6));
    let mut l = L3::new(ZeroMmio, INPUTS);
    let mut bus = ();
    {
        let f = c.request(&mut bus, &h, (), Demand::Gate);
        hw::testing::assert_send(&f);
        println!("cpu {}", size_of_val(&f));
    }
    {
        let f = l.request(&mut bus, &h, Target::Shared, Demand::Gate);
        hw::testing::assert_send(&f);
        println!("l3 {}", size_of_val(&f));
    }
}
proptest! {
 #[test]
 fn wrap(initial:u64,delta:u32){
   let t=initial.wrapping_add(u64::from(delta));
   prop_assert_eq!(extend_cycles(initial,t as u32),t);
 }
 #[test]
 fn eligible(hz in 0..2_000_000_000u64,boost:bool){
   let(_s,c)=running();
   let t=c.table().unwrap();
   let eligible=|p:&&qcom_epss::Point|p.hz>=hz && (boost||!p.boost);
   prop_assert_eq!(t.select(hz,boost).ok(),t.points().iter().filter(eligible).min_by_key(|p|p.hz).copied());
 }
}
#[test]
fn restore_terminal_alias() {
    let s = Sim::new(
        Model::new(ModelConfig {
            boot: 11,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), Config::holi(INPUTS, 6));
    c.start(&s).unwrap();
    assert_eq!(c.requested().unwrap().hz, 1_728_000_000);
    c.set(0, false).unwrap();
    c.stop(&s).unwrap();
    assert_eq!(s.mmio().read(REG_PERF_STATE), 11);
}

#[test]
fn pending_gt_does_not_publish_restoration() {
    let (s, mut c) = running();
    s.with_device(|d, cx| {
        d.inject(cx, Injection::Status(6));
        d.inject(cx, Injection::Locked(true));
    });
    let irq = c.irq_handle();
    assert_eq!(
        c.on_irq(irq.take_irq().unwrap()),
        Err(Error::Device(Fault::LimitPending))
    );
    assert!(s.irq_asserted());
    assert_eq!(c.poll_limit(), Err(Error::Device(Fault::LimitPending)));
    assert_eq!(c.stop(&s), Err(Error::Device(Fault::LimitPending)));
    assert_eq!(c.state(), State::Running);
    assert_eq!(s.mmio().read(REG_INTR_STATUS), 6);
    s.with_device(|d, cx| d.inject(cx, Injection::Locked(false)));
    assert_eq!(c.poll_limit(), Ok(Limit::Restored));
    assert_eq!(c.poll_limit(), Ok(Limit::Clear));
    assert_eq!(s.mmio().read(REG_INTR_STATUS), 2);
}

#[test]
fn a_reasserted_limit_keeps_stop_retryable() {
    let (s, mut c) = running();
    s.with_device(|d, cx| d.inject(cx, Injection::Limit(Some(20))));
    let irq = c.irq_handle();
    assert_eq!(
        c.on_irq(irq.take_irq().unwrap()),
        Ok(Limit::Capped(384_000_000))
    );
    assert_eq!(c.stop(&s), Err(Error::Device(Fault::LimitPending)));
    assert_eq!(c.state(), State::Running);
    assert!(s.irq_asserted());
    s.with_device(|d, cx| d.inject(cx, Injection::Limit(None)));
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert!(!s.irq_asserted());
}

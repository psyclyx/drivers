//! Holi wake configuration, sleep request and replay into GIC and TLMM.
use hw::{
    Fence, Mmio,
    time::{ms, us},
};
use proptest::prelude::*;
use qcom_mpm::{
    Config, Controller, Error, Invalid, Mask, Pin, Settings, State, Trigger, Wait,
    regs::{MPM_REG_ENABLE, MPM_REG_RISING_EDGE, MPM_REG_STATUS, TIMER_LO},
};
use qcom_mpm_model::{IPC_BASE, Injection, Model, ModelConfig};
use sim::{DMA_BASE, Sim, trace};
#[test]
fn replay_to_gic() {
    let model = gic_model::ModelConfig {
        it_lines: 15,
        ..gic_model::ModelConfig::default()
    };
    let parent = Sim::new(gic_model::GicModel::new(model), DMA_BASE);
    let cfg = gic::Config::for_iidr(model.iidr, &gic::Firmware::default(), false);
    let dist = gic::Distributor::new(parent.mmio(), cfg).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    c.start(&h).unwrap();
    let dp = Pin::new(93).unwrap();
    let dm = Pin::new(94).unwrap();
    let tsens = Pin::new(89).unwrap();
    let edge = dp.intid().unwrap();
    let level = tsens.intid().unwrap();
    assert_eq!(edge, 292);
    assert_eq!(dm.intid(), Some(edge));
    dist.set_trigger(edge, gic::Trigger::Edge).unwrap();
    dist.set_trigger(level, gic::Trigger::Level).unwrap();
    h.run(c.configure(&h, dp, Trigger::Rising, true)).unwrap();
    h.run(c.configure(&h, tsens, Trigger::High, true)).unwrap();
    h.run(c.prepare(&h, None)).unwrap();
    c.enter_sleep(&h).unwrap();
    assert!(!h.irq_asserted());
    h.with_device(|d, _| {
        d.input(dp, true);
        d.input(dm, true);
        d.input(tsens, true);
    });
    assert!(h.irq_asserted());
    let raw = c.irq_handle().take_irq().unwrap();
    let wake = c.on_irq(&h, raw).unwrap();
    assert!(wake.pending.has(tsens));
    assert_eq!(wake.pending.pins().count(), 3);
    assert_eq!(wake.replay().collect::<Vec<_>>(), [dp]);
    for pin in wake.replay() {
        dist.set_pending(pin.intid().unwrap(), true).unwrap();
    }
    assert!(dist.is_pending(edge).unwrap());
    assert!(!dist.is_pending(level).unwrap());
    h.with_device(|d, _| d.finish());
    h.run(c.enable(&h, dm, false)).unwrap();
    assert!(!c.settings().enable.has(dp));
    assert!(!c.settings().enable.has(dm));
    let rec = h.records();
    assert_eq!(trace::count_writes(&rec, IPC_BASE), 1);
    let fences = trace::fences(&rec).map(|v| v.1).collect::<Vec<_>>();
    assert_eq!(fences, [Fence::DmaWrite, Fence::Full]);
}
#[test]
fn tlmm_falling() {
    let local = Sim::new(qcom_tlmm_model::TlmmModel::default(), DMA_BASE);
    let mut tlmm = qcom_tlmm::Controller::new(local.mmio());
    let gpio = qcom_tlmm::Pin::new(22).unwrap();
    let pin = Pin::new(gpio.mpm().unwrap()).unwrap();
    assert_eq!(pin.number(), 21);
    assert_eq!(pin.spi(), None);
    tlmm.interrupt(gpio, Trigger::Falling).unwrap();
    tlmm.wake(gpio, true).unwrap();
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    c.start(&h).unwrap();
    h.run(c.configure(&h, pin, Trigger::Falling, true)).unwrap();
    h.run(c.prepare(&h, None)).unwrap();
    c.enter_sleep(&h).unwrap();
    local.with_device(|d, _| d.input(gpio, true));
    h.with_device(|d, _| d.input(pin, true));
    assert!(!h.irq_asserted());
    local.with_device(|d, _| d.input(gpio, false));
    h.with_device(|d, _| d.input(pin, false));
    assert!(h.irq_asserted());
    let report = c.resume(&h).unwrap();
    assert_eq!(report.replay().collect::<Vec<_>>(), [pin]);
    assert!(tlmm.take_irq(gpio).unwrap());
    tlmm.wake(gpio, false).unwrap();
}
#[test]
fn timer_and_stale_status() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    c.start(&h).unwrap();
    assert_eq!(c.enter_sleep(&h), Err(Error::Invalid(Invalid::State)));
    let pin = Pin::new(12).unwrap();
    h.run(c.configure(&h, pin, Trigger::Both, true)).unwrap();
    h.run(c.prepare(&h, None)).unwrap();
    c.enter_sleep(&h).unwrap();
    h.with_device(|d, _| d.input(pin, true));
    assert!(c.resume(&h).unwrap().edges.has(pin));
    h.with_device(|d, _| d.finish());
    assert_ne!(m.read(MPM_REG_STATUS), 0);
    h.run(c.prepare(&h, Some(19_200))).unwrap();
    assert_eq!(m.read(MPM_REG_STATUS), 0);
    c.enter_sleep(&h).unwrap();
    assert!(!h.irq_asserted());
    h.advance_to(hw::Instant::from_nanos(1_000_000));
    assert!(h.irq_asserted());
    assert!(h.with_device(|d, _| d.timed));
    assert_eq!(c.resume(&h).unwrap().pending, Mask::default());
    h.with_device(|d, _| d.finish());
    h.run(c.prepare(&h, None)).unwrap();
    c.resume(&h).unwrap();
    assert_eq!(h.with_device(|d, _| d.requests), 2);
}
#[test]
fn worker_rechecks_sticky_status_before_replaying_an_edge() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    c.start(&h).unwrap();
    let first = Pin::new(12).unwrap();
    let other = Pin::new(79).unwrap();
    for pin in [first, other] {
        h.run(c.configure(&h, pin, Trigger::Both, true)).unwrap();
    }
    let irq = c.irq_handle();
    h.run(c.prepare(&h, None)).unwrap();
    c.enter_sleep(&h).unwrap();
    h.with_device(|d, _| d.input(first, true));
    let queued = irq.take_irq().unwrap();
    assert_eq!(c.resume(&h).unwrap().edges, queued);
    h.with_device(|d, _| d.finish());
    h.run(c.prepare(&h, None)).unwrap();
    c.enter_sleep(&h).unwrap();
    h.with_device(|d, _| d.input(other, true));
    let current = irq.take_irq().unwrap();
    assert_eq!(c.on_irq(&h, queued), Err(Error::Invalid(Invalid::Stale)));
    assert_eq!(c.state(), State::Sleeping);
    // An extra edge between capture and the worker is still in RAM.
    h.with_device(|d, _| d.input(first, false));
    let wake = c.on_irq(&h, current).unwrap();
    assert!(wake.edges.has(first));
    assert!(wake.edges.has(other));
}

#[test]
fn withdrawal_preserves_the_outstanding_write_and_its_settling_time() {
    for (latency, wait) in [(0, 4), (8, 14)] {
        let model = Model::new(ModelConfig {
            latency: us(latency),
            ..ModelConfig::default()
        });
        let h = Sim::new(model, DMA_BASE);
        let m = h.mmio();
        let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
        c.start(&h).unwrap();
        assert!(h.run_within(us(1), c.prepare(&h, Some(0x345))).is_none());
        c.resume(&h).unwrap();
        assert!(
            h.run_within(us(wait - 1), c.prepare(&h, Some(0x456)))
                .is_none()
        );
        assert_eq!(trace::count_writes(&h.records(), TIMER_LO.offset), 1);
        assert_eq!(m.read(TIMER_LO), 0x345);
        assert_eq!(trace::count_writes(&h.records(), IPC_BASE), 0);
        h.run(c.prepare(&h, Some(0x567))).unwrap();
        assert_eq!(h.with_device(|d, _| d.deadline()), 0x567);
        c.enter_sleep(&h).unwrap();
        assert_eq!(trace::count_writes(&h.records(), IPC_BASE), 1);
    }
}

#[test]
fn stop_waits_out_the_last_pin_write_after_cancellation() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    c.start(&h).unwrap();
    let pin = Pin::new(12).unwrap();
    assert!(
        h.run_within(us(2), c.configure(&h, pin, Trigger::Rising, true))
            .is_none()
    );
    assert!(h.run_within(us(2), c.stop(&h)).is_none());
    assert_eq!(trace::count_writes(&h.records(), MPM_REG_ENABLE.offset), 0);
    h.run(c.stop(&h)).unwrap();
    assert_eq!(h.now().as_nanos(), 90_000);
    assert_eq!(m.read(MPM_REG_RISING_EDGE), 0);
}

#[test]
fn posted_writes_and_restore() {
    let boot = ModelConfig {
        deadline: 0x0000_0001_ffff_ffff,
        settings: Settings {
            enable: Mask([u32::MAX, 0x1234, 7]),
            polarity: Mask([u32::MAX, 0x1234, 7]),
            ..Settings::default()
        },
        latency: us(8),
        ..ModelConfig::default()
    };
    let h = Sim::new(Model::new(boot), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    let snap = c.start(&h).unwrap();
    assert_eq!(snap.settings, boot.settings);
    let pin = Pin::new(12).unwrap();
    h.run(c.configure(&h, pin, Trigger::Both, true)).unwrap();
    assert!(h.now().as_nanos() >= 50_000);
    assert_eq!(m.read(MPM_REG_ENABLE), u32::MAX);
    assert!(c.settings().rising.has(pin));
    assert!(c.settings().falling.has(pin));
    assert!(!c.settings().polarity.has(pin));
    assert_eq!(c.settings().enable.0[1], 0x1234);
    h.run(c.prepare(&h, Some(0x1234_5678_0000_0003))).unwrap();
    assert_eq!(h.with_device(|d, _| d.deadline()), 0x1234_5678_0000_0003);
    h.run(c.stop(&h)).unwrap();
    assert_eq!(c.start(&h).unwrap(), snap);
}
#[test]
fn readback_failure() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    c.start(&h).unwrap();
    let pin = Pin::new(12).unwrap();
    h.with_device(|d, _| d.inject(Some(Injection::Lock(MPM_REG_RISING_EDGE.offset))));
    let res = h.run_within(ms(2), c.configure(&h, pin, Trigger::Rising, true));
    assert!(
        matches!(res,Some(Err(Error::Timeout{waiting_for:Wait::Request(offset),..})) if offset==MPM_REG_RISING_EDGE.offset)
    );
    assert_eq!(c.state(), State::Changing);
    assert_eq!(c.enter_sleep(&h), Err(Error::Invalid(Invalid::State)));
    h.with_device(|d, _| d.inject(None));
    h.run(c.stop(&h)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    c.start(&h).unwrap();
    h.run(c.prepare(&h, None)).unwrap();
    h.with_device(|d, _| d.vanish());
    assert_eq!(c.enter_sleep(&h), Err(Error::Gone));
}
#[test]
fn route_table() {
    let parents = (0..96)
        .filter_map(|i| Pin::new(i).unwrap().spi().map(|spi| (i, spi)))
        .collect::<Vec<_>>();
    assert_eq!(
        parents,
        [
            (5, 296),
            (12, 422),
            (86, 183),
            (89, 314),
            (90, 315),
            (93, 260),
            (94, 260)
        ]
    );
    assert_eq!(Pin::new(96), Err(Error::Invalid(Invalid::Pin(96))));
    for i in 0..156 {
        if let Ok(gpio) = qcom_tlmm::Pin::new(i)
            && let Some(parent) = gpio.mpm()
        {
            assert_eq!(Pin::new(parent).unwrap().spi(), None);
        }
    }
}
proptest! {
#[test]
fn edge_replay(s in any::<[u32;3]>(),e in any::<[u32;3]>(),r in any::<[u32;3]>(),f in any::<[u32;3]>()){
let settings=Settings{enable:Mask(e),rising:Mask(r),falling:Mask(f),polarity:Mask::default()};
let wake=settings.pending(Mask(s));
let mut expected=Vec::new();
for n in 0..96u8{
let i=usize::from(n)/32;
let bit=1<<(n%32);
let pin=Pin::new(n).unwrap();
prop_assert_eq!(wake.pending.has(pin),s[i]&e[i]&bit!=0);
if s[i]&e[i]&(r[i]|f[i])&bit!=0&&!(n==94&&expected.last()==Some(&93)){expected.push(n);}
}
prop_assert_eq!(wake.replay().map(Pin::number).collect::<Vec<_>>(),expected);
}
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut c = Controller::new(hw::testing::ZeroMmio, hw::testing::ZeroMmio, Config::HOLI);
    let pin = Pin::new(12).unwrap();
    {
        let f = c.configure(&h, pin, Trigger::Rising, true);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.enable(&h, pin, true);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.prepare(&h, None);
        hw::testing::assert_send(&f);
        println!("prepare {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn abort_unpublished_deadline() {
    use rpm::sleep::Wake as Handoff;
    let h = Sim::new(Model::default(), DMA_BASE);
    let m = h.mmio();
    let mut c = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    c.start(&h).unwrap();
    for retry in [false, true] {
        assert!(c.ready());
        assert!(
            h.run_within(us(0), Handoff::prepare(&mut c, &h, Some(0xabcd)))
                .is_none()
        );
        assert_eq!(c.state(), State::Preparing);
        assert_eq!(c.notify(&h), Err(Invalid::State.into()));
        if !retry {
            Handoff::resume(&mut c, &h).unwrap();
            assert!(c.ready());
        }
        let compare = 0x1234_5678_dead_beef;
        h.run(Handoff::prepare(&mut c, &h, Some(compare))).unwrap();
        assert_eq!(h.with_device(|d, _| d.deadline()), compare);
        assert_eq!(trace::count_writes(&h.records(), IPC_BASE), 0);
        Handoff::resume(&mut c, &h).unwrap();
    }
}

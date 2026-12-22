//! Holi clock monitor routing, bounds and cancellation.
use hw::{
    Bound,
    testing::ZeroMmio,
    time::{ms, us},
};
use proptest::prelude::*;
use qcom_cc::{
    Block, Error, Fault, Invalid, Wait, dispcc, gcc,
    meter::{Config, Meter, Path, Source, Timeouts, Windows, frequency, memory_hz},
    regs::debug::{self as r, MEASURE_CNT},
};
use qcom_cc_model::{Injection, Model, ModelConfig, Stall};
use sim::{DMA_BASE, Sim, SimMmio};
use std::collections::BTreeSet;

type World = Sim<Model>;
type TestMeter = Meter<SimMmio<Model>>;
const DISPLAY: Source = Source::Display(dispcc::DISP_CC_MDSS_MDP_CLK);
const UFS: Source = Source::Gcc(gcc::GCC_UFS_PHY_AXI_CLK);
fn setup() -> (World, World, World, World, TestMeter) {
    let global = Sim::new(Model::new(Block::Gcc), DMA_BASE);
    let cpu = Sim::new(Model::with_config(ModelConfig::Cpu), DMA_BASE);
    let display = Sim::new(Model::new(Block::Dispcc), DMA_BASE);
    let memory = Sim::new(
        Model::with_config(ModelConfig::Memory { period_ps: 625 }),
        DMA_BASE,
    );
    global.with_device(|d, _| {
        d.counter.signal_hz = 192_000_000;
        d.poke(r::GCC_DEBUG_CLK_CTL.offset, 0x8a00_0030);
        d.poke(r::GCC_DEBUG_DIV_CTL.offset, 0x181b);
        d.poke(r::GCC_DEBUG_CBCR.offset, 0x1000);
        d.poke(r::XO_DIV4_CBCR.offset, 0x8001);
        d.poke(r::MEASURE_CTL.offset, 0x8402_0000);
    });
    cpu.with_device(|d, _| d.poke(0, 0x8000_f831));
    display.with_device(|d, _| {
        d.poke(r::DISP_DEBUG_CLK_CTL.offset, 0xa500_0004);
        d.poke(r::DISP_DEBUG_DIV_CTL.offset, 0x101);
        d.poke(r::DISP_DEBUG_CBCR.offset, 0x11);
    });
    let meter = Meter::new(
        Windows {
            gcc: global.mmio(),
            cpu: Some(cpu.mmio()),
            display: Some(display.mmio()),
            memory: Some(memory.mmio()),
        },
        Config::LINUX,
    )
    .unwrap();
    (global, cpu, display, memory, meter)
}

fn restored(g: &World, c: &World, d: &World) {
    g.with_device(|m, _| {
        assert_eq!(m.word(r::GCC_DEBUG_CLK_CTL.offset), 0x8a00_0030);
        assert_eq!(m.word(r::GCC_DEBUG_DIV_CTL.offset), 0x181b);
        assert_eq!(m.word(r::GCC_DEBUG_CBCR.offset), 0x1000);
        assert_eq!(m.word(r::XO_DIV4_CBCR.offset), 0x8001);
        assert_eq!(m.word(r::MEASURE_CTL.offset), 0x8402_0000);
        assert_eq!(m.counter.violations, 0);
    });
    c.with_device(|m, _| assert_eq!(m.word(0), 0x8000_f831));
    d.with_device(|m, _| {
        assert_eq!(m.word(r::DISP_DEBUG_CLK_CTL.offset), 0xa500_0004);
        assert_eq!(m.word(r::DISP_DEBUG_DIV_CTL.offset), 0x101);
        assert_eq!(m.word(r::DISP_DEBUG_CBCR.offset), 0x11);
    });
}

#[test]
fn bindings() {
    let mut total = 0;
    for (block, count) in [(Block::Gcc, 112), (Block::Dispcc, 14)] {
        let mut selectors = BTreeSet::new();
        for clock in block.clocks() {
            let source = match block {
                Block::Gcc => Source::Gcc(clock.id),
                Block::Dispcc => Source::Display(clock.id),
                Block::Gpucc => unreachable!(),
            };
            if let Ok(route) = source.route() {
                block.clock(clock.id).unwrap();
                let selector = match route.path {
                    Path::Direct => route.gcc,
                    Path::Display(sel) => u16::from(sel),
                    _ => panic!("unexpected route"),
                };
                assert!(selectors.insert(selector));
            }
        }
        assert_eq!(selectors.len(), count);
        total += count;
    }
    for source in [
        Source::L3,
        Source::Power,
        Source::Perf,
        Source::Cnoc,
        Source::Ipa2x,
        Source::Snoc,
        Source::HwkmCore,
        Source::HwkmAhb,
        Source::PkaCore,
        Source::PkaAhb,
        Source::Memory,
    ] {
        source.route().unwrap();
        total += 1;
    }
    assert_eq!(total, 137);
    assert_eq!(UFS.route().unwrap().gcc, 0x121);
    assert_eq!(DISPLAY.route().unwrap().path, Path::Display(8));
    assert!(Source::Gcc(u16::MAX).route().is_err());
}

#[test]
fn measured() {
    let (g, c, d, mc, mut meter) = setup();
    assert_eq!(meter.config(), Config::LINUX);
    let mut elapsed = 0;
    for (source, sel, div) in [
        (UFS, 0x121, 1),
        (Source::Perf, 0xba, 8),
        (DISPLAY, 0x41, 4),
        (Source::Snoc, 7, 1),
    ] {
        let start = g.now();
        let value = g.run(meter.measure(&g, source)).unwrap();
        assert!(value.abs_diff(192_000_000 * div) < 10000 * div);
        assert!(g.now().since(start) > ms(28));
        g.with_device(|m, _| {
            let samples = &m.counter.samples[elapsed..];
            assert_eq!(samples.len(), 2);
            assert_eq!(samples[0].ticks, 4096);
            assert_eq!(samples[1].ticks, 131_072);
            assert!(samples.iter().all(|w| w.selector == sel));
        });
        elapsed += 2;
        restored(&g, &c, &d);
    }
    c.with_device(|m, _| assert!(m.writes.contains(&(0, 0x8000_8251))));
    d.with_device(|m, _| {
        assert!(
            m.writes
                .contains(&(r::DISP_DEBUG_CLK_CTL.offset, 0xa500_0008))
        );
    });
    let n = g.records().len();
    assert_eq!(
        g.run(meter.measure(&g, Source::Memory)).unwrap(),
        1_600_000_000
    );
    assert_eq!(g.records().len(), n);
    mc.with_device(|m, _| m.poke(r::MCCC_PERIOD.offset, 0));
    assert_eq!(
        g.run(meter.measure(&g, Source::Memory)),
        Err(Error::Device(Fault::Period))
    );
    mc.with_device(|m, _| m.vanish());
    assert_eq!(g.run(meter.measure(&g, Source::Memory)), Err(Error::Gone));
    g.with_device(|m, _| m.inject(Injection::Counts([0x12, 0x12])));
    assert_eq!(g.run(meter.measure(&g, UFS)).unwrap(), 0);
}

#[test]
fn cancel_and_recover() {
    let (g, c, d, _, mut meter) = setup();
    for at in [0, 2, 1200, 3000, 25000] {
        assert_eq!(g.run_within(us(at), meter.measure(&g, DISPLAY)), None);
        assert!(meter.pending());
        if at == 0 {
            assert_eq!(g.run_within(us(0), meter.restore(&g)), None);
            assert!(meter.pending());
            g.with_device(|m, _| assert_ne!(m.word(r::MEASURE_CTL.offset) & r::CLR_CNT, 0));
        }
        assert_eq!(
            g.run(meter.measure(&g, UFS)),
            Err(Invalid::Measuring.into())
        );
        g.run(meter.restore(&g)).unwrap();
        assert!(!meter.pending());
        restored(&g, &c, &d);
    }
    g.with_device(|m, _| m.inject(Injection::Stall(Stall::Measure)));
    assert!(matches!(
        g.run(meter.measure(&g, Source::Power)),
        Err(Error::Timeout {
            waiting_for: Wait::Measure,
            ..
        })
    ));
    assert!(!meter.pending());
    restored(&g, &c, &d);
    g.with_device(|m, _| m.inject(Injection::Clear));
    assert!(g.run(meter.measure(&g, UFS)).is_ok());
}

#[test]
fn readback_and_claim() {
    let (g, c, d, _, mut meter) = setup();
    g.with_device(|m, _| m.inject(Injection::Ignore(r::GCC_DEBUG_CLK_CTL.offset)));
    assert!(matches!(
        g.run(meter.measure(&g, DISPLAY)),
        Err(Error::Device(Fault::Readback(_)))
    ));
    restored(&g, &c, &d);
    assert!(!meter.pending());
    g.with_device(|m, _| m.inject(Injection::Clear));
    assert_eq!(g.run_within(us(3), meter.measure(&g, Source::L3)), None);
    c.with_device(|m, _| m.inject(Injection::Ignore(0)));
    assert!(g.run(meter.restore(&g)).is_err());
    assert!(meter.pending());
    c.with_device(|m, _| m.inject(Injection::Clear));
    g.run(meter.restore(&g)).unwrap();
    restored(&g, &c, &d);
    g.with_device(|m, _| m.poke(r::MEASURE_CTL.offset, r::CNT_EN));
    assert_eq!(
        g.run(meter.measure(&g, DISPLAY)),
        Err(Invalid::Measuring.into())
    );
}

#[test]
fn no_mapping() {
    let w = Windows {
        gcc: ZeroMmio,
        display: None,
        cpu: None,
        memory: None,
    };
    let cfg = Config {
        timeouts: Timeouts {
            sample: Bound::new(ms(1), us(0)),
            ..Timeouts::LINUX
        },
    };
    assert!(Meter::new(w, cfg).is_err());
    let mut meter = Meter::new(w, Config::LINUX).unwrap();
    let h = hw::NopHal;
    for source in [DISPLAY, Source::Memory, Source::L3] {
        let r = hw::hal::block_on(meter.measure(&h, source), || panic!("unexpected wait"));
        assert_eq!(r, Err(Invalid::Input.into()));
    }
    {
        let f = meter.measure(&h, UFS);
        hw::testing::assert_send(&f);
        println!("measure {}", size_of_val(&f));
    }
}

proptest! {
    #[test]
    fn rate(short in 0..=MEASURE_CNT, full in 0..=MEASURE_CNT, d in 1..=255u8, ps in 1..=u32::MAX) {
        let base = ((u128::from(full)*2+3)*4_800_000)/(2*131_072+7);
        let expected = if short == full { 0 } else { base * u128::from(d) };
        prop_assert_eq!(u128::from(frequency(short,full,d).unwrap()),expected);
        let rate = memory_hz(ps).unwrap();
        prop_assert!(rate*u64::from(ps)<=1_000_000_000_000);
        prop_assert!((rate+1)*u64::from(ps)>1_000_000_000_000);
    }
}

fn attempt(plan: &probe::Removal) -> Result<(), Error> {
    use probe::{Faulty, audit};
    let (g, c, d, mc, _) = setup();
    let mut cfg = Config::LINUX;
    cfg.timeouts.sample.poll = ms(10);
    let maps = Windows {
        gcc: Faulty::new(g.mmio(), plan),
        display: Some(Faulty::new(d.mmio(), plan)),
        cpu: Some(Faulty::new(c.mmio(), plan)),
        memory: Some(Faulty::new(mc.mmio(), plan)),
    };
    let mut meter = Meter::new(maps, cfg)?;
    for source in [Source::Memory, DISPLAY, Source::Perf] {
        g.run_within(ms(120), meter.measure(&g, source))
            .expect("meter hung")?;
    }
    for (s, map) in [(&g, r::GCC), (&d, r::DISP), (&c, r::CPU), (&mc, r::MC)] {
        let trace = s.records();
        assert_eq!(audit::fences(&trace, map).count(), 0);
        assert_eq!(audit::sync(&trace, map).count(), 0);
    }
    Ok(())
}
#[test]
fn removal() {
    let total = probe::Removal::after(u64::MAX);
    attempt(&total).unwrap();
    println!("meter {} accesses", total.accesses());
    for i in 0..=total.accesses() {
        let plan = probe::Removal::after(i);
        match attempt(&plan) {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "at {i}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {i}"),
        }
    }
}

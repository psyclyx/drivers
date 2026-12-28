//! Statistics and the monitor behind them.
use arm_smmu_pmu::{Error, Fault, Invalid, Phase, Stat, Statistics};
use arm_smmu_pmu_model::{BASE, Model, Monitor, SECOND};
use hw::{Kind, mmio::Window, time::ms};
use probe::{Faulty, Removal};
use sim::{DMA_BASE, Sim, SimMmio};

fn world() -> Sim<Model> {
    Sim::new(Model::new(8, 2, 32), DMA_BASE)
}
fn stats(s: &Sim<Model>) -> Statistics<Window<SimMmio<Model>>> {
    Statistics::new(Window::new(s.mmio(), SECOND), 0x1000, BASE).unwrap()
}
#[test]
fn run_and_stop() {
    let s = world();
    let mut fw = Monitor::new(&s);
    for (bytes, base) in [(0x5db, BASE), (0x1000, u64::MAX)] {
        let t = Statistics::new(s.mmio(), bytes, base);
        assert_eq!(t.err(), Some(Invalid::Window.into()));
    }
    let mut t = stats(&s);
    assert_eq!(t.sample(), Err(Invalid::State.into()));
    s.run(t.start(&s, &mut fw)).unwrap();
    assert_eq!(fw.writes, [(0x584, 1), (0x584, 0), (0x690, 0)]);
    assert_eq!(s.run(t.start(&s, &mut fw)), Err(Invalid::State.into()));
    for (i, stat) in Stat::ALL.into_iter().enumerate() {
        s.with_device(|m, _| m.count_stat(stat, i as u32 + 1));
    }
    t.sample().unwrap();
    s.with_device(|m, _| m.count_stat(Stat::Walks, u32::MAX));
    t.sample().unwrap();
    for (i, stat) in Stat::ALL.into_iter().enumerate() {
        let more = if stat == Stat::Walks {
            u64::from(u32::MAX)
        } else {
            0
        };
        assert_eq!(t.total(stat), i as u64 + 1 + more);
    }
    fw.writes.clear();
    s.run(t.stop(&s, &mut fw)).unwrap();
    assert_eq!(fw.writes, [(0x584, 2), (0x690, 0x3_0000)]);
    assert_eq!((t.phase(), t.total(Stat::MainLookup)), (Phase::Off, 1));
    // A second stop asks nobody.
    s.run(t.stop(&s, &mut fw)).unwrap();
    assert_eq!(fw.writes.len(), 2);
}
#[test]
fn refused_lost_and_dropped_writes() {
    for (k, done) in [(0, false), (1, true), (2, false)] {
        let s = world();
        let mut fw = Monitor::new(&s);
        let mut t = stats(&s);
        fw.fail = Some((k, Kind::Unsupported, done));
        assert_eq!(
            s.run(t.start(&s, &mut fw)),
            Err(Fault::Monitor(Kind::Unsupported).into())
        );
        assert_eq!(t.phase(), Phase::Unsure);
        assert_eq!(s.run(t.start(&s, &mut fw)), Err(Invalid::State.into()));
        s.run(t.stop(&s, &mut fw)).unwrap();
        s.with_device(|m, _| assert_eq!((m.control, m.banks), (2, 0x3_0000)));
        s.run(t.start(&s, &mut fw)).unwrap();
    }
    let s = world();
    let mut fw = Monitor::new(&s);
    let mut t = stats(&s);
    fw.hang = Some(2);
    assert_eq!(s.run_within(ms(1), t.start(&s, &mut fw)), None);
    assert_eq!(t.phase(), Phase::Unsure);
    s.run(t.stop(&s, &mut fw)).unwrap();
    assert_eq!(t.phase(), Phase::Off);
}
#[test]
fn removal() {
    let cycle = |plan: &Removal, lost: Option<usize>| {
        let s = world();
        let mut fw = Monitor::new(&s);
        fw.fail = lost.map(|n| (n, Kind::Gone, false));
        let m = Window::new(Faulty::new(s.mmio(), plan), SECOND);
        let mut t = Statistics::new(m, 0x1000, BASE).unwrap();
        s.run(async {
            t.start(&s, &mut fw).await?;
            t.sample()?;
            t.stop(&s, &mut fw).await
        })
    };
    let plan = Removal::after(u64::MAX);
    cycle(&plan, None).unwrap();
    println!("{} accesses", plan.accesses());
    assert_eq!(plan.accesses(), 40);
    for k in 0..40 {
        assert_eq!(cycle(&Removal::after(k), None), Err(Error::Gone), "k={k}");
    }
    for n in 0..5 {
        let never = Removal::after(u64::MAX);
        assert_eq!(cycle(&never, Some(n)), Err(Error::Gone), "call {n}");
    }
}
/// A monitor that accepts everything.
struct Accept;
impl scm::Scm for Accept {
    type Error = Kind;
    fn call<H: hw::Hal + ?Sized>(
        &mut self,
        _: &H,
        _: &scm::Request,
    ) -> impl Future<Output = Result<scm::Reply, Kind>> {
        core::future::ready(Ok(scm::Reply([0; 3])))
    }
}
#[test]
fn send() {
    let nop = hw::NopHal::new();
    let mut t = Statistics::new(hw::ArrayMmio::<1024>::new(), 0x1000, BASE).unwrap();
    let mut fw = Accept;
    {
        let f = t.start(&nop, &mut fw);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    let f = t.stop(&nop, &mut fw);
    hw::testing::assert_send(&f);
    println!("stop {}", size_of_val(&f));
}

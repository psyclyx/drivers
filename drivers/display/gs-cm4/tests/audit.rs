//! Cold startup over DSIM, removal and cancellation during panel supply delays.
use gs_cm4::power::{Rail, Supplies};
use gs_cm4_model::Power;
use hw::time::{ms, us};
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn cancelled_start_finishes_settling_before_withdrawal() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    for cut in [us(100), ms(1), ms(4), us(10999)] {
        let mut supplies = Supplies::OFF;
        let mut rails = Power::default();
        let t = h.now();
        assert_eq!(h.run_within(cut, supplies.prepare(&mut rails, &h)), None);
        let n = supplies.enabled();
        h.run(supplies.off(&mut rails, &h)).unwrap();
        let expected = if n == 1 { ms(2) } else { ms(13) };
        assert_eq!(h.now().since(t), expected);
        assert_eq!(rails.votes.len(), 2 * n);
        assert_eq!(rails.votes.last(), Some(&(Rail::Vddi, false)));
    }
}

#[test]
fn cancelled_stop_observes_delays_at_reset_and_before_repower() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut supplies = Supplies::ON;
    let mut rails = Power::default();
    let t = h.now();
    assert_eq!(
        h.run_within(us(100), supplies.pre_disable(&mut rails, &h)),
        None
    );
    h.run(supplies.pre_disable(&mut rails, &h)).unwrap();
    assert_eq!(h.now().since(t), ms(1));
    for count in [1, 0] {
        assert_eq!(h.run_within(us(600), supplies.off(&mut rails, &h)), None);
        assert_eq!(supplies.enabled(), count);
    }
    h.run(supplies.prepare(&mut rails, &h)).unwrap();
    assert_eq!(h.now().since(t), ms(14));
    assert_eq!(
        rails.votes,
        [
            (Rail::Vddd, false),
            (Rail::Vci, false),
            (Rail::Vddi, false),
            (Rail::Vddi, true),
            (Rail::Vci, true)
        ]
    );
}

fn run(plan: &probe::Removal) -> (Sim<exynos_dsim_model::Host>, Result<(), hw::Kind>) {
    use dsi_model::CHANNEL;
    use exynos_dsim::{Clock, Config as HostConfig, Instance, Mode as HostMode};
    use exynos_dsim_model::{Host, bind};
    use gs_cm4::{Config, Controller, LaneRate, Mode, Resolution, Revision, Scan, Settings, Te};

    let s = Sim::new(Host::new(gs_cm4_model::Glass::bus(CHANNEL)), DMA_BASE);
    let regs = probe::Faulty::new(s.mmio(), plan);
    let mode = Mode {
        resolution: Resolution::Wqhd,
        scan: Scan::Variable(Te::Hz240),
    };
    let timing = HostMode {
        te_idle_us: Mode::IDLE_US,
        te_variation: Mode::VARIATION,
        ..HostMode::new(mode.link(CHANNEL))
    };
    let clock = Clock::calculate(24_576_000, LaneRate::Standard as u16, 20).unwrap();
    let result = s
        .run_within(ms(1000), async {
            let mut host = bind(&regs, HostConfig::new(Instance::Primary, timing, clock))
                .map_err(|e| e.kind())?;
            let mut panel = Controller::new(Config::new(CHANNEL, Revision::Evt1)).unwrap();
            panel.prepared(&s);
            host.configure(&s).await.map_err(|e| e.kind())?;
            host.start(&s).await.map_err(|e| e.kind())?;
            panel.identify(&mut host, &s).await.map_err(|e| e.kind())?;
            panel
                .enable(&mut host, &s, Settings::new(mode))
                .await
                .map_err(|e| e.kind())?;
            panel
                .brightness(&mut host, &s, 1234)
                .await
                .map_err(|e| e.kind())?;
            let status = panel.check(&mut host, &s).await.map_err(|e| e.kind())?;
            assert_eq!(status, 0x9c);
            panel.disable(&mut host, &s).await.map_err(|e| e.kind())?;
            host.stop(&s).await.map_err(|e| e.kind())
        })
        .expect("panel command stalled");
    (s, result)
}

#[test]
fn panel_and_host_removal() {
    use probe::{Record, Removal, audit};
    let plan = Removal::after(u64::MAX);
    let (s, result) = run(&plan);
    result.unwrap();
    let trace = s.records();
    let map = exynos_dsim_model::map();
    for record in &trace {
        if let Record::Mmio(io) = &record.record {
            assert!(hw::regmap::lookup(map, io.offset).is_some(), "{io:?}");
        }
    }
    assert_eq!(audit::fences(&trace, map).count(), 0);
    assert_eq!(audit::sync(&trace, map).count(), 0);
    let total = plan.accesses();
    println!("panel accesses {total}");
    assert!(total > 2);
    for k in 0..=total {
        let cut = Removal::after(k);
        match run(&cut).1 {
            Ok(()) => assert_eq!(cut.lost_reads(), 0, "at {k}"),
            Err(e) => assert_eq!(e, hw::Kind::Gone, "at {k}"),
        }
    }
}

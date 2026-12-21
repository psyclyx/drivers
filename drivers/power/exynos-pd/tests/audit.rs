//! Register ordering and surprise removal on every access boundary.
use exynos_pd::{
    Bank, Banks, Config, Controller, Cpu, Domain, Error, Mode, Timeouts, Unit, idle, regs::NSCODE,
    regs::PMU, suspend,
};
use exynos_pd_model::{Firmware, Model, ModelConfig, NSCODE_BASE, base};
use hw::Window;
use probe::{Faulty, Removal, audit};
use sim::{DMA_BASE, Sim};

fn run(plan: &Removal, deep: bool) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(
        Model::new(ModelConfig {
            on: 1 << Domain::Dpub as u8,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let m = Faulty::new(s.mmio(), plan);
    let result = s
        .run_within(hw::time::ms(1000), async {
            if deep {
                let timing = cpuidle::Timing {
                    entry_us: 2,
                    exit_us: 1,
                    minimum_us: 10,
                };
                let cpu = Cpu::new(0, 0).unwrap();
                let mut pmu = exynos_pmu::Controller::new(
                    &m,
                    Firmware(&s),
                    exynos_pmu::Config {
                        cpus: [0; 8],
                        enables: [1, 2],
                    },
                );
                let views = Unit::ALL
                    .iter()
                    .copied()
                    .filter(|&u| Mode::Stop.uses(u))
                    .map(|u| Bank::new(u, Window::new(&m, base(u)), u.bytes()).unwrap())
                    .collect::<Vec<_>>();
                let map = Banks::new(&views)?;
                let config = idle::Config {
                    slots: [idle::Slot {
                        cpu,
                        timing,
                        power: psci::PowerState::decode(psci::Format::Original, 0x10000).unwrap(),
                    }],
                    clusters: [idle::Cluster {
                        members: 1,
                        allowed: 1,
                        timing,
                    }],
                    system: Some(idle::Sicd {
                        allowed: 1,
                        timing,
                        external: 1,
                        enables: [1, 2],
                    }),
                    boot: 0,
                    online: 1,
                };
                let mut ctl = idle::Controller::new(Window::new(&m, NSCODE_BASE), config)?;
                ctl.start(&mut pmu, &s)?;
                s.with_device(|d, _| d.external(0, true));
                let req = idle::Request {
                    cpu: 0,
                    limits: cpuidle::Limits::ANY,
                    system: Some(exynos_pmu::WakeMask::MASKED),
                    cluster: true,
                };
                ctl.prepare(&map, &mut pmu, &s, req)?.unwrap();
                ctl.exit(&map, &mut pmu, &s, 0, false)?;
                ctl.stop(&s)?;
                let cfg = suspend::Config {
                    cpu,
                    mode: Mode::Stop,
                    require_cp: false,
                    timeouts: Timeouts::LINUX,
                };
                let mut sys = suspend::Controller::new(cfg, &mut [])?;
                let stats = cpuidle::exynos::Counters {
                    ap_down: 0,
                    early: 0,
                    mif_down: 0,
                    mif_request: 0,
                };
                sys.prepare(&map, &mut pmu, &s, &stats, exynos_pmu::WakeMask::MASKED)?;
                sys.resume(&map, &mut pmu, &s, &stats).await?;
                return Ok(());
            }
            let views = [Unit::CmuDpub, Unit::SysDpub]
                .map(|u| Bank::new(u, Window::new(&m, base(u)), u.bytes()).unwrap());
            let map = Banks::new(&views)?;
            let mut pmu = syscon::Direct::new(&m, 0x4000);
            let mut monitor = smccc_model::Model::default();
            let mut storage = [0; Domain::Dpub.words()];
            let mut c = Controller::new(Config::new(Domain::Dpub), &mut storage)?;
            c.start(&map, &pmu, &s)?;
            c.set(&map, &mut pmu, &mut monitor, &s, false).await?;
            c.set(&map, &mut pmu, &mut monitor, &s, true).await?;
            Ok(())
        })
        .expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    for deep in [false, true] {
        let plan = Removal::after(u64::MAX);
        let (s, r) = run(&plan, deep);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, PMU).count(), 0);
        assert_eq!(audit::sync(&trace, PMU).count(), 0);
        assert_eq!(audit::fences(&trace, auxiliary()).count(), 0);
        assert_eq!(audit::sync(&trace, auxiliary()).count(), 0);
        assert!(plan.accesses() > 2);
        println!("{} accesses", plan.accesses());
        for k in 0..=plan.accesses() {
            let removal = Removal::after(k);
            match run(&removal, deep).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        }
    }
}

fn auxiliary() -> hw::RegMap {
    static MAP: std::sync::LazyLock<Vec<hw::RegInfo>> = std::sync::LazyLock::new(|| {
        [
            (NSCODE, NSCODE_BASE),
            (exynos_pd::regs::INTERRUPT, base(Unit::Interrupt)),
            (exynos_pd::regs::CMU, base(Unit::CmuDpub)),
            (exynos_pd::regs::SYSREG, base(Unit::SysDpub)),
        ]
        .into_iter()
        .flat_map(|(regs, base)| {
            regs.iter().map(move |r| hw::RegInfo {
                offset: base + r.offset,
                ..*r
            })
        })
        .collect()
    });
    &MAP
}

//! GS UFS with real clock, PMU, DVFS, GSA mailbox and HSI2 operations.
//! All external policy, firmware responses and register origins are modeled.
mod common;

use clock::{Demand, Provider as _};
use common::{ESim, exynos_cfg, exynos_tasks, make_dev, make_list, round_trip};
use exynos_cmu::{
    Cmu, Controller as Clocks,
    id::{GATE_UFS_EMBD, GATE_UFS_EMBD_FMP, UFS_EMBD, UMUX_CLKCMU_HSI2_UFS_EMBD},
};
use exynos_cmu_model::{Model as ClockModel, banks};
use exynos_pmu::{Controller as Pmu, Gate};
use exynos_pmu_model::{Firmware, PmuModel};
use google_gsa::{Config as MailboxConfig, Controller as Mailbox};
use google_gsa_model::Gsa;
use gs_dvfs::{
    Controller as Dvfs,
    clocks::{Clocks as Domains, Output},
};
use gs_dvfs_model::{Plugin, domain};
use hw::{Kind, Mmio, Window};
use sim::{DMA_BASE, Sim};
use ufs::{
    Controller, Error, Fault, Transport,
    exynos::{Action, Iocc, Windows, fmp::Provider},
};
use ufs_model::exynos::{self as model, ExynosModel, Kdn};

const KEEP: u32 = 0x5600_004a;
fn field() -> Iocc {
    Iocc::new(model::IOCC, 0x30, 0x30).unwrap()
}

#[test]
fn iocc_verification_and_removal() {
    let s = ESim::new(
        ExynosModel::new(model::ModelConfig {
            iocc: Some(KEEP),
            ..model::ModelConfig::default()
        }),
        DMA_BASE,
    );
    let regs = Window::new(s.mmio(), model::HSI2);
    let mut sys = syscon::Direct::new(Window::new(s.mmio(), model::HSI2), 4096);
    let mut supply = ExynosModel::provider(&s);
    supply(Action::PhyPower(true)).unwrap();
    let io = field();
    let reserved = Iocc::new(model::IOCC, !KEEP, !KEEP).unwrap();
    assert_eq!(
        reserved.apply(&mut sys, true),
        Err(Error::Device(Fault::Coherence(Kind::Invalid)))
    );
    assert_eq!(regs.read(model::IOCC), KEEP);
    s.with_device(|d, _| d.inject(model::Fault::Iocc));
    assert_eq!(
        io.apply(&mut sys, true),
        Err(Error::Device(Fault::Coherence(Kind::Device)))
    );
    assert_eq!(regs.read(model::IOCC), KEEP);
    s.with_device(|d, _| d.clear_faults());
    io.apply(&mut sys, true).unwrap();
    assert_eq!(regs.read(model::IOCC), KEEP | 0x30);
    io.apply(&mut sys, false).unwrap();
    assert_eq!(regs.read(model::IOCC), KEEP);
    s.with_device(|d, _| d.vanish());
    assert_eq!(io.apply(&mut sys, true), Err(Error::Gone));
}

#[test]
fn fixed_unipro_clock_and_shared_hsi2() {
    let clock_sim = Sim::new(
        ClockModel::new(exynos_cmu_model::ModelConfig::default()),
        DMA_BASE,
    );
    let regs = banks(&clock_sim, [Cmu::Top, Cmu::Hsi2]);
    let mut clocks = Clocks::new(&regs, exynos_cmu::Config::LINUX).unwrap();
    clocks.start(&clock_sim).unwrap();
    // Synthetic firmware's choice of fixed source and divider.
    clock_sim
        .run(clocks.set_parent(&clock_sim, UFS_EMBD, 2))
        .unwrap();
    let source = clock_sim
        .run(clocks.set_rate(&clock_sim, UFS_EMBD, 200_000_000))
        .unwrap();
    clock_sim
        .run(clocks.set_parent(&clock_sim, UMUX_CLKCMU_HSI2_UFS_EMBD, 1))
        .unwrap();
    // Acquire the internal bus floor before enabling the UFS interfaces.
    let mut service = Plugin::default();
    let mut int = Dvfs::new(domain(0), true);
    clock_sim.run(int.start(&mut service, &clock_sim)).unwrap();
    let mut outputs = [Output::new(&mut int, 0, u32::MAX).unwrap()];
    let mut dvfs = Domains::new(&mut outputs).unwrap();
    clock_sim
        .run(dvfs.request(&mut service, &clock_sim, 0, Demand::from_khz(720_000)))
        .unwrap();
    assert_eq!(service.running[0], 1_000_000);
    for id in [GATE_UFS_EMBD, GATE_UFS_EMBD_FMP] {
        let inherited = clocks.channel(id).unwrap();
        clock_sim
            .run(clocks.request(&mut (), &clock_sim, id, Demand::Gate))
            .unwrap();
        assert!(clocks.requested(id));
        assert_eq!(clocks.channel(id).unwrap(), inherited);
    }
    let mclk = clocks.rate(UFS_EMBD).unwrap();
    assert_eq!(mclk, source);
    assert_eq!(clocks.rate(UMUX_CLKCMU_HSI2_UFS_EMBD), Ok(mclk));
    let cfg = model::ModelConfig {
        mclk: u32::try_from(mclk).unwrap(),
        kdn: true,
        iocc: Some(KEEP),
        ..model::ModelConfig::default()
    };
    let config = exynos_cfg(&cfg);
    let s = ESim::new(ExynosModel::new(cfg), DMA_BASE);
    let pmu_sim = Sim::new(PmuModel::default(), DMA_BASE);
    let mut pmu = Pmu::new(pmu_sim.mmio(), Firmware(&pmu_sim), exynos_pmu_model::CONFIG);
    let mut observe = ExynosModel::provider(&s);
    let power = |action| {
        let Action::PhyPower(on) = action else {
            panic!("non-PMU operation {action:?}")
        };
        if on {
            pmu.acquire(Gate::Ufs)
        } else {
            pmu.release(Gate::Ufs)
        }
        .map_err(|_| Fault::Resource)?;
        assert_eq!(pmu.enabled(Gate::Ufs), Ok(on));
        observe(action)
    };
    let map = |offset| Window::new(s.mmio(), offset);
    let windows = Windows {
        hci: map(model::HCI),
        unipro: map(model::UNIPRO),
        pma: map(model::PMA),
    };
    let gsa = Sim::new(Gsa::default(), DMA_BASE);
    let mut client = Mailbox::new(gsa.mmio(), gsa.alloc(4096, 4096), MailboxConfig::LINUX).unwrap();
    client.start(&gsa).unwrap();
    let keys = Kdn::new(&s, client);
    let mut smc = smccc_model::Model::default();
    for _ in 0..4 {
        smc.status(0);
    }
    let sys = syscon::Direct::new(map(model::HSI2), 4096);
    let resources = Provider::new(&gsa, keys, smc, sys, power).with_iocc(field());
    let mut c = Controller::new_exynos(s.mmio(), windows, resources, config).unwrap();
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = exynos_tasks(&s, &c);
    s.with_device(|d, _| d.inject(model::Fault::Iocc));
    assert_eq!(
        s.run(c.enable(&s)),
        Err(Error::Device(Fault::Coherence(Kind::Device)))
    );
    assert!(!s.with_device(|d, _| d.phy_powered()));
    assert_eq!(map(model::HSI2).read(model::IOCC), KEEP);
    assert_eq!(
        map(model::HSI2).read(ufs::exynos::regs::HSI2_KDN_CONTROL_MONITOR),
        0
    );
    let mut info = s
        .run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    assert_eq!(map(model::HSI2).read(model::IOCC), KEEP | 0x30);
    assert_eq!(c.pwr_info().gear_rx, 4);
    round_trip(&s, &mut list);
    let mut service_slot = ufs::service::Slot::new(common::alloc(&s, 512));
    let ports = ufs::pm::Ports {
        host: &mut c,
        list: &mut list,
        dev: &mut dev,
        tasks: &mut tasks,
        service: &mut service_slot,
        info: &mut info,
    };
    let mut cycle = ufs::pm::Session::new(ports, ufs::pm::Target::PowerDown, &[0]).unwrap();
    assert!(!s.run(cycle.suspend(&s)).unwrap().keep_vcc());
    assert!(!s.with_device(|d, _| d.phy_powered()));
    for id in [GATE_UFS_EMBD_FMP, GATE_UFS_EMBD] {
        clock_sim
            .run(clocks.request(&mut (), &clock_sim, id, Demand::Off))
            .unwrap();
    }
    clock_sim
        .run(dvfs.request(&mut service, &clock_sim, 0, Demand::Off))
        .unwrap();
    assert_eq!(service.running[0], 500_000);
    clock_sim
        .run(dvfs.request(&mut service, &clock_sim, 0, Demand::from_khz(720_000)))
        .unwrap();
    for id in [GATE_UFS_EMBD, GATE_UFS_EMBD_FMP] {
        clock_sim
            .run(clocks.request(&mut (), &clock_sim, id, Demand::Gate))
            .unwrap();
    }
    s.run(cycle.resume(&s)).unwrap();
    assert!(cycle.restarted());
    assert_eq!(map(model::HSI2).read(model::IOCC), KEEP | 0x30);
    round_trip(&s, &mut list);
    s.run(c.power_off(&s)).unwrap();
    assert!(list.on_stop().is_empty());
    c.fmp_provider().keys().service().stop(&gsa).unwrap();
    assert!(!pmu.enabled(Gate::Ufs).unwrap());
    for id in [GATE_UFS_EMBD_FMP, GATE_UFS_EMBD] {
        clock_sim
            .run(clocks.request(&mut (), &clock_sim, id, Demand::Off))
            .unwrap();
    }
    clock_sim
        .run(dvfs.request(&mut service, &clock_sim, 0, Demand::Off))
        .unwrap();
    assert_eq!(service.running[0], 500_000);
    clocks.stop(&clock_sim).unwrap();
}

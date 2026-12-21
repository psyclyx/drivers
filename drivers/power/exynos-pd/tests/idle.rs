//! CPU power coordination from C2 through cluster and system idle.
mod common;
use common::{pmu, world};
use cpuidle::{Limits, Timing};
use exynos_pd::{
    Banks, Cpu, Domain, Error, Fault, Hint, Invalid, Mode, Unit,
    idle::{Cluster, Config, Controller, Request, Sicd, Slot, State},
    regs,
};
use exynos_pd_model::{Injection, NSCODE_BASE, banks};
use exynos_pmu::WakeMask;
use hw::{Instant, Reg, Window};
use proptest::prelude::*;
fn timing(us: u32) -> Timing {
    Timing {
        minimum_us: us,
        entry_us: us / 2,
        exit_us: us / 4,
    }
}
fn cfg() -> Config<3, 2> {
    let slots = [(0, 0), (4, 2), (5, 3)].map(|(core, hint)| Slot {
        cpu: Cpu::new(core, hint).unwrap(),
        timing: timing(100),
        power: psci::PowerState::decode(psci::Format::Original, 0x10000).unwrap(),
    });
    Config {
        slots,
        clusters: [
            Cluster {
                members: 1,
                allowed: 0,
                timing: timing(1000),
            },
            Cluster {
                members: 6,
                allowed: 6,
                timing: timing(1000),
            },
        ],
        system: Some(Sicd {
            allowed: 7,
            timing: timing(5000),
            external: 5,
            enables: [0xf000, 0x44],
        }),
        boot: 0,
        online: 7,
    }
}
fn request(cpu: usize) -> Request<WakeMask> {
    Request {
        cpu,
        limits: Limits::ANY,
        cluster: true,
        system: Some(WakeMask::MASKED),
    }
}
#[test]
fn topology() {
    for i in 0..7 {
        let mut config = cfg();
        match i {
            0 => config.clusters[1].members |= 1,
            1 => config.clusters[1].allowed |= 1,
            2 => config.slots[0].cpu.inform = config.slots[2].cpu.inform,
            3 => config.slots[0].cpu.status = config.slots[2].cpu.status,
            4 => config.boot = 4,
            5 => config.slots[0].cpu.status = Reg::new(0x0304),
            _ => config.slots[0].power.id = 0x10_0000,
        }
        assert!(Controller::new(hw::testing::ZeroMmio, config).is_err());
    }
}
#[test]
fn phases() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| Mode::Sicd.uses(u));
    let map = Banks::new(&views).unwrap();
    let mut ctl = Controller::new(Window::new(h.mmio(), NSCODE_BASE), cfg()).unwrap();
    ctl.start(&mut pmu, &h).unwrap();
    let slots = cfg().slots;
    h.with_device(|d, _| {
        d.external(0, true);
        d.external(2, true);
        d.set_pmu(slots[2].cpu.status, 1);
    });
    assert!(
        !ctl.prepare(&map, &mut pmu, &h, request(1))
            .unwrap()
            .unwrap()
            .cluster
    );
    let last = ctl
        .prepare(&map, &mut pmu, &h, request(2))
        .unwrap()
        .unwrap();
    assert!(last.cluster && !last.system);
    assert_eq!(slots[2].cpu.hint(&pmu).unwrap(), Hint::Cluster);
    assert!(slots[2].cpu.detecting(&pmu).unwrap());
    assert_eq!(ctl.stop(&h), Err(Invalid::Busy.into()));
    // The requesting CPU must wait for the other cluster's last CPU.
    assert!(
        !ctl.prepare(&map, &mut pmu, &h, request(0))
            .unwrap()
            .unwrap()
            .system
    );
    ctl.exit(&map, &mut pmu, &h, 0, false).unwrap();
    h.with_device(|d, _| d.set_pmu(slots[2].cpu.status, 0));
    assert!(!slots[2].cpu.detecting(&pmu).unwrap());
    let entry = ctl
        .prepare(&map, &mut pmu, &h, request(0))
        .unwrap()
        .unwrap();
    assert!(entry.system && !entry.cluster);
    assert_eq!(slots[0].cpu.hint(&pmu).unwrap(), Hint::Sicd);
    assert_eq!(ctl.state(), State::Sleeping);
    assert_eq!(ctl.set_busy(1), Err(Invalid::Busy.into()));
    let fw = sim::Sim::new(
        psci_model::Model::new(psci_model::ModelConfig {
            format: psci::Format::Original,
            ..psci_model::ModelConfig::default()
        }),
        sim::DMA_BASE,
    );
    let mut mon = psci_model::Conduit::new(&fw, fw.mmio());
    let mut psci = psci::Controller::new(psci::Config::LINUX);
    psci.start(&fw, &mut mon).unwrap();
    entry
        .run(&psci, &mut mon, psci::Entry::new(0x2000, 9).unwrap())
        .unwrap();
    assert_eq!(psci.count(&mut mon, psci_model::BOOT, 0x10000).unwrap(), 1);
    h.with_device(|d, _| {
        assert_eq!(d.pmu(regs::WAKEUP_INT_EN), 0xf000);
        d.set_pmu(regs::SYSTEM_CTRL, 1 << 14);
        d.cancel(1, true);
    });
    // Another core wakes first. It must clear the shared enables once.
    let out = ctl.exit(&map, &mut pmu, &h, 1, false).unwrap();
    assert!(out.cluster && out.system && out.cancelled);
    h.with_device(|d, _| {
        assert_eq!(d.pmu(regs::WAKEUP_INT_EN), 0);
        assert_eq!(d.pmu(regs::SYSTEM_CTRL), 0);
    });
    assert!(!ctl.exit(&map, &mut pmu, &h, 2, false).unwrap().cluster);
    assert!(!ctl.exit(&map, &mut pmu, &h, 0, false).unwrap().system);
    assert_eq!(ctl.idle(), 0);
    for s in slots {
        assert_eq!(s.cpu.hint(&pmu).unwrap(), Hint::C1);
    }
    ctl.stop(&h).unwrap();
}
#[test]
fn allow() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| u == Unit::Interrupt);
    let map = Banks::new(&views).unwrap();
    let mut ctl = Controller::new(Window::new(h.mmio(), NSCODE_BASE), cfg()).unwrap();
    ctl.start(&mut pmu, &h).unwrap();
    h.with_device(|d, _| {
        d.external(0, true);
        d.external(2, true);
    });
    for i in 0..6 {
        let mut peer = request(1);
        let mut req = request(0);
        ctl.set_busy(u64::from(i == 0)).unwrap();
        h.with_device(|d, _| d.external(2, i != 1));
        if i == 2 {
            peer.limits.latency_us = 1100;
        }
        if i == 3 {
            req.system = None;
        }
        if i == 4 {
            peer.limits.wake = Some(Instant::from_nanos(3_000_000));
        }
        ctl.prepare(&map, &mut pmu, &h, peer).unwrap().unwrap();
        ctl.prepare(&map, &mut pmu, &h, request(2))
            .unwrap()
            .unwrap();
        let entry = ctl.prepare(&map, &mut pmu, &h, req).unwrap().unwrap();
        assert_eq!(entry.system, i == 5);
        for cpu in 0..3 {
            ctl.exit(&map, &mut pmu, &h, cpu, false).unwrap();
        }
    }
    let mut short = request(0);
    short.limits.latency_us = 0;
    assert_eq!(ctl.prepare(&map, &mut pmu, &h, short).unwrap(), None);
    assert_eq!(ctl.idle(), 0);
}
#[test]
fn hotplug() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| u == Unit::Interrupt);
    let map = Banks::new(&views).unwrap();
    let mut ctl = Controller::new(Window::new(h.mmio(), NSCODE_BASE), cfg()).unwrap();
    ctl.start(&mut pmu, &h).unwrap();
    let slots = cfg().slots;
    ctl.hotplug(&mut pmu, 2, false).unwrap();
    assert_eq!(slots[2].cpu.hint(&pmu).unwrap(), Hint::C2);
    assert_eq!(
        ctl.prepare(&map, &mut pmu, &h, request(2)),
        Err(Invalid::Cpu(2).into())
    );
    assert!(
        ctl.prepare(&map, &mut pmu, &h, request(1))
            .unwrap()
            .unwrap()
            .cluster
    );
    assert_eq!(ctl.hotplug(&mut pmu, 2, true), Err(Invalid::Busy.into()));
    ctl.exit(&map, &mut pmu, &h, 1, false).unwrap();
    ctl.hotplug(&mut pmu, 1, false).unwrap();
    assert_eq!(slots[1].cpu.hint(&pmu).unwrap(), Hint::Cluster);
    assert_eq!(ctl.online(), 1);
    ctl.hotplug(&mut pmu, 2, true).unwrap();
    assert_eq!(slots[2].cpu.hint(&pmu).unwrap(), Hint::C1);
    assert_eq!(ctl.online(), 5);
}
#[test]
fn failures() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| u == Unit::Interrupt);
    let map = Banks::new(&views).unwrap();
    let mut config = cfg();
    config.online = 1;
    let mut ctl = Controller::new(Window::new(h.mmio(), NSCODE_BASE), config).unwrap();
    ctl.start(&mut pmu, &h).unwrap();
    h.with_device(|d, _| {
        d.external(0, true);
        d.external(2, true);
        d.inject(Injection::Pmu(0x3a80));
    });
    assert_eq!(
        ctl.prepare(&map, &mut pmu, &h, request(0)),
        Err(Error::Device(Fault::Transport(hw::Kind::Device)))
    );
    assert_eq!(ctl.pending(), Some(0));
    assert_eq!(ctl.state(), State::Changing);
    h.with_device(|d, _| d.inject(Injection::Pmu(0x3964)));
    assert!(ctl.exit(&map, &mut pmu, &h, 0, true).is_err());
    assert_eq!(ctl.state(), State::Returning);
    let out = ctl.exit(&map, &mut pmu, &h, 0, false).unwrap();
    assert!(out.cancelled && out.system);
    assert_eq!(ctl.state(), State::Running);
    assert_eq!(ctl.pending(), None);
    h.with_device(|d, _| {
        assert_eq!(d.pmu(regs::WAKEUP_INT_EN), 0);
        assert_eq!(d.pmu(regs::CPU_INFORM), 0);
    });
    ctl.prepare(&map, &mut pmu, &h, request(0))
        .unwrap()
        .unwrap();
    h.with_device(|d, _| d.vanish());
    assert_eq!(ctl.exit(&map, &mut pmu, &h, 0, false), Err(Error::Gone));
}
proptest! {
#[test]
fn cpu_slots(core:u8,hint:u8){
    let c=Cpu::new(core,hint);
    prop_assert_eq!(c.is_some(),core<9&&hint<9);
    if let Some(c)=c{
        prop_assert!(c.valid());
        prop_assert_eq!(c.inform.offset,0x860+usize::from(hint)*4);
        prop_assert_eq!(c.status.offset,[0x1004,0x1084,0x1104,0x1184,0x1304,0x1384,0x1404,0x1484,0x1604][usize::from(core)]);
    }
}
}

#[test]
fn suspend() {
    use exynos_pd::suspend;
    for early in [false, true] {
        let mut fw = gs_acpm_model::Firmware::default();
        let mut initial = [0; 96];
        initial[43] = 0x50_0000;
        initial[90] = 12;
        initial[91] = u32::MAX;
        initial[95] = 50;
        fw.export(b"FLEXPMU_DBG", &initial);
        let remote = sim::Sim::new(fw, sim::DMA_BASE);
        let mut acpm = gs_acpm_model::bind(remote.mmio(), gs_acpm_model::CONFIG).unwrap();
        acpm.start(&remote).unwrap();
        let export = acpm.find(b"FLEXPMU_DBG").unwrap().unwrap();
        let stats = acpm.flexpmu().unwrap().unwrap();
        let h = world(Domain::Mfc);
        let mut pmu = exynos_pmu::Controller::new(
            h.mmio(),
            exynos_pd_model::Firmware(&h),
            exynos_pmu::Config {
                cpus: [0; 8],
                enables: [0x37, 0xf8],
            },
        );
        let views = banks(&h, |u| Mode::Sleep.uses(u));
        let map = Banks::new(&views).unwrap();
        let cpu = cfg().slots[0].cpu;
        let config = suspend::Config {
            mode: Mode::Sleep,
            cpu,
            require_cp: true,
            timeouts: common::fast(),
        };
        let mut storage = [0; Mode::Sleep.words()];
        let mut sys = suspend::Controller::new(config, &mut storage).unwrap();
        assert_eq!(
            sys.prepare(&map, &mut pmu, &h, &stats, WakeMask::MASKED),
            Err(Invalid::Busy.into())
        );
        assert_eq!(sys.state(), suspend::State::Running);
        h.with_device(|d, _| {
            d.set_pmu(regs::PMU_CP_STAT, 1);
            d.set(Unit::CmuPeric0, Reg::new(0x1810), 42);
        });
        sys.prepare(&map, &mut pmu, &h, &stats, WakeMask::MASKED)
            .unwrap();
        assert_eq!(cpu.hint(&pmu).unwrap(), Hint::Sleep);
        assert_eq!(sys.state(), suspend::State::Suspended);
        remote.with_device(|fw, _| {
            if early {
                fw.set(export.start() as usize, Reg::new(90 * 4), 13);
            } else {
                fw.set(export.start() as usize, Reg::new(91 * 4), 0);
                fw.set(export.start() as usize, Reg::new(95 * 4), 52);
            }
        });
        h.with_device(|d, _| {
            d.wake([0x33, 0x41]);
            d.reset(Unit::CmuPeric0);
            d.inject(Injection::Pmu(0x3964));
        });
        assert!(h.run(sys.resume(&map, &mut pmu, &h, &stats)).is_err());
        assert_eq!(sys.state(), suspend::State::Returning);
        assert_eq!(
            h.run(sys.abort(&map, &mut pmu, &h)),
            Err(Invalid::State.into())
        );
        // The wake decision survives a retry even after ACPM disappears.
        remote.with_device(|fw, _| fw.vanish());
        let report = h.run(sys.resume(&map, &mut pmu, &h, &stats)).unwrap();
        assert_eq!(report.early, early);
        assert_eq!(report.counts.ap_down, u32::from(!early));
        assert_eq!(report.counts.early, u32::from(early));
        assert_eq!(report.counts.mif_down, if early { 0 } else { 2 });
        assert_eq!(report.counts.mif_request, 0x50);
        assert_eq!(report.reason.0, [0x33, 0x40]);
        assert_eq!(sys.state(), suspend::State::Running);
        assert_eq!(cpu.hint(&pmu).unwrap(), Hint::C1);
        h.with_device(|d, _| assert_eq!(d.word(Unit::CmuPeric0, Reg::new(0x1810)), 42));
    }
}
#[test]
fn abort() {
    use exynos_pd::suspend;
    let mut fw = gs_acpm_model::Firmware::default();
    fw.export(b"FLEXPMU_DBG", &[0; 96]);
    let remote = sim::Sim::new(fw, sim::DMA_BASE);
    let mut acpm = gs_acpm_model::bind(remote.mmio(), gs_acpm_model::CONFIG).unwrap();
    acpm.start(&remote).unwrap();
    let stats = acpm.flexpmu().unwrap().unwrap();
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| Mode::Stop.uses(u));
    let map = Banks::new(&views).unwrap();
    let cpu = cfg().slots[0].cpu;
    let mut sys = suspend::Controller::new(
        suspend::Config {
            mode: Mode::Stop,
            cpu,
            require_cp: false,
            timeouts: common::fast(),
        },
        &mut [],
    )
    .unwrap();
    for pos in [Some(0x3964), Some(cpu.inform.offset), None] {
        if let Some(reg) = pos {
            h.with_device(|d, _| d.inject(Injection::Pmu(reg)));
        }
        let result = sys.prepare(&map, &mut pmu, &h, &stats, WakeMask::MASKED);
        assert_eq!(result.is_ok(), pos.is_none());
        assert_eq!(
            sys.state(),
            if pos.is_none() {
                suspend::State::Suspended
            } else {
                suspend::State::Arming
            }
        );
        if pos.is_some() {
            // An interrupted arm can leave an entire interrupt bank enabled.
            let bank = regs::WAKEUP_INT_EN.at(1, 32);
            h.with_device(|d, _| {
                d.set_pmu(bank, u32::MAX);
                d.inject(Injection::Unlatched(bank.offset));
            });
            assert_eq!(
                h.run(sys.abort(&map, &mut pmu, &h)),
                Err(Fault::Readback(bank.offset).into())
            );
            assert_eq!(sys.state(), suspend::State::Returning);
        }
        h.with_device(|d, _| d.inject(Injection::Pmu(cpu.inform.offset)));
        assert!(h.run(sys.abort(&map, &mut pmu, &h)).is_err());
        assert_eq!(sys.state(), suspend::State::Clearing);
        h.run(sys.abort(&map, &mut pmu, &h)).unwrap();
        assert_eq!(sys.state(), suspend::State::Running);
        assert_eq!(cpu.hint(&pmu).unwrap(), Hint::C1);
        assert_eq!(h.with_device(|d, _| d.pmu(regs::WAKEUP_INT_EN)), 0);
    }
}
proptest! {
#[test]
fn cal_modes(normal:u8,alternate in proptest::option::of(any::<u8>()),link in proptest::option::of(any::<bool>())){
    let modes=exynos_pd::suspend::Modes{normal,pcie_on:alternate};
    let result=modes.select(link);
    let code=match (link,alternate){(Some(true),Some(id))=>id,_=>normal};
    prop_assert_eq!(result.is_ok(),[0,3,8,14].contains(&code));
    if let Ok(m)=result{prop_assert_eq!(m as u8,code);}
}
}

#[test]
fn dvfs_interlock() {
    use cpuidle::exynos::Hold;
    let h = world(Domain::Mfc);
    let mut p = pmu(&h);
    let views = banks(&h, |u| Mode::Sicd.uses(u));
    let map = Banks::new(&views).unwrap();
    let mut c = Controller::new(Window::new(h.mmio(), NSCODE_BASE), cfg()).unwrap();
    assert!(!c.hold(6));
    c.start(&mut p, &h).unwrap();
    assert!(!c.hold(2));
    assert!(c.hold(6));
    assert!(c.hold(6));
    assert_eq!(c.held(), 6);
    assert_eq!(c.stop(&h), Err(Invalid::Busy.into()));
    assert_eq!(c.hotplug(&mut p, 1, false), Err(Invalid::Busy.into()));
    for cpu in [1, 2, 0] {
        let entry = c.prepare(&map, &mut p, &h, request(cpu)).unwrap().unwrap();
        assert!(!entry.cluster && !entry.system);
    }
    for cpu in [0, 2] {
        c.exit(&map, &mut p, &h, cpu, false).unwrap();
    }
    c.release(6);
    assert!(
        c.prepare(&map, &mut p, &h, request(2))
            .unwrap()
            .unwrap()
            .cluster
    );
    assert!(!c.hold(6));
    assert!(c.hold(1));
    let enter = c.prepare(&map, &mut p, &h, request(0)).unwrap().unwrap();
    assert!(!enter.system);
    for cpu in [0, 1, 2] {
        c.exit(&map, &mut p, &h, cpu, false).unwrap();
    }
    c.release(1);
    c.hotplug(&mut p, 1, false).unwrap();
    c.hotplug(&mut p, 2, false).unwrap();
    assert!(!c.hold(6));
    c.stop(&h).unwrap();
}

#[test]
fn clock_change_cancelled_before_firmware_runs() {
    cancel_clock(false);
}

#[test]
fn clock_change_cancelled_after_firmware_runs() {
    cancel_clock(true);
}

fn cancel_clock(early_reply: bool) {
    use core::{
        pin::pin,
        task::{Context, Waker},
    };
    use gs_acpm_model::{CONFIG, Firmware, bind};
    use gs_dvfs::{
        cpu::{Change, Cluster as Clock, Config as CpuConfig, Services},
        opp::{Limits as Rates, Table},
    };
    use gs_dvfs_model::{Plugin, domain};
    use sim::{DMA_BASE, Sim};
    let h = world(Domain::Mfc);
    let mut p = pmu(&h);
    let mut idle = Controller::new(Window::new(h.mmio(), NSCODE_BASE), cfg()).unwrap();
    idle.start(&mut p, &h).unwrap();
    let mut firmware = Firmware::new(Plugin::default());
    firmware.add(1, gs_acpm::Kind::Queue, 8, 4, true);
    let s = Sim::new(firmware, DMA_BASE);
    let mut acpm = bind(s.mmio(), CONFIG).unwrap();
    acpm.start(&s).unwrap();
    let mut channel = acpm.channel::<4, _>(1, &s).unwrap();
    let mut service = Services {
        bus: &mut channel,
        idle: &mut idle,
        monitored: 6,
    };
    let config = CpuConfig {
        cpus: 6,
        need_awake: true,
        require_tmu: true,
        resume: None,
    };
    let mut clock = Clock::new(Table::new(domain(0), Rates::OPEN).unwrap(), config).unwrap();
    assert_eq!(s.run(clock.start(&mut service, &s)), Ok(1_000_000));
    s.with_device(|d, _| d.automatic = false);
    {
        let mut change = pin!(clock.apply(&mut service, &s, Change::Target(2)));
        assert!(
            change
                .as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        if early_reply {
            s.with_device(|d, _| {
                d.progress();
                assert_eq!(d.service.running[0], 1_500_000);
            });
        }
    }
    assert!(clock.pending());
    assert_eq!(service.idle.held(), 6);
    assert_eq!(
        service.idle.hotplug(&mut p, 2, false),
        Err(Invalid::Busy.into())
    );
    s.with_device(|d, _| {
        if !early_reply {
            assert_eq!(d.service.running[0], 1_000_000);
            d.progress();
        }
        assert_eq!(d.service.running[0], 1_500_000);
        d.automatic = true;
    });
    assert!(clock.stop(&s).is_err());
    s.run(clock.restore(&mut service, &s)).unwrap();
    assert!(!clock.pending());
    assert_eq!(service.idle.held(), 0);
    s.with_device(|d, _| assert_eq!(d.service.running[0], 1_000_000));
    s.run(clock.apply(&mut service, &s, Change::Online(false)))
        .unwrap();
    service.idle.hotplug(&mut p, 2, false).unwrap();
    service.idle.hotplug(&mut p, 1, false).unwrap();
    assert_eq!(
        s.run(clock.apply(&mut service, &s, Change::Online(true))),
        Err(gs_dvfs::Invalid::Awake.into())
    );
    service.idle.hotplug(&mut p, 1, true).unwrap();
    s.run(clock.apply(&mut service, &s, Change::Online(true)))
        .unwrap();
    clock.stop(&s).unwrap();
    acpm.stop(&s).unwrap();
    idle.stop(&h).unwrap();
}

#[test]
fn recheck_local_cluster_and_system_deadlines_after_programming() {
    // Account for a microsecond of PMU work at the publication fence.
    struct Delay<'a>(&'a sim::Sim<exynos_pd_model::Model>);
    impl hw::Barrier for Delay<'_> {
        fn fence(&self, f: hw::Fence) {
            self.0.fence(f);
            self.0.advance(hw::time::us(1));
        }
    }
    impl hw::Clock for Delay<'_> {
        fn now(&self) -> Instant {
            self.0.now()
        }
    }
    impl hw::Diag for Delay<'_> {}

    for (cpu, earlier, budget) in [(0, 0, 100), (2, 2, 1000), (0, 6, 5000)] {
        let h = world(Domain::Mfc);
        let mut pmu = pmu(&h);
        let views = banks(&h, |u| u == Unit::Interrupt);
        let map = Banks::new(&views).unwrap();
        let mut config = cfg();
        config.online = earlier | (1 << cpu);
        let mut ctl = Controller::new(Window::new(h.mmio(), NSCODE_BASE), config).unwrap();
        ctl.start(&mut pmu, &h).unwrap();
        h.with_device(|d, _| {
            d.external(0, true);
            d.external(2, true);
        });
        let mut limited = request(if earlier == 0 { cpu } else { 1 });
        limited.limits.wake = Some(h.now() + hw::time::us(budget));
        if earlier != 0 {
            ctl.prepare(&map, &mut pmu, &h, limited).unwrap().unwrap();
            if earlier == 6 {
                ctl.prepare(&map, &mut pmu, &h, request(2))
                    .unwrap()
                    .unwrap();
            }
        }
        let req = if earlier == 0 { limited } else { request(cpu) };
        assert_eq!(ctl.prepare(&map, &mut pmu, &Delay(&h), req), Ok(None));
        assert_eq!(
            (ctl.state(), ctl.pending(), ctl.idle()),
            (State::Running, None, earlier)
        );
        assert_eq!(config.slots[cpu].cpu.hint(&pmu), Ok(Hint::C1));
        for i in 0..2 {
            assert_eq!(
                h.with_device(|d, _| d.pmu(regs::WAKEUP_INT_EN.at(i, 32))),
                0
            );
        }
        for peer in 1..=2 {
            if earlier & (1 << peer) != 0 {
                let out = ctl.exit(&map, &mut pmu, &h, peer, false).unwrap();
                assert_eq!(out.cluster, earlier == 6 && peer == 1);
                assert!(!out.system);
            }
        }
        ctl.stop(&h).unwrap();
    }
}

#[test]
fn missing_cancel_sample_blocks_other_entries_until_the_cpu_returns() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| u == Unit::Interrupt);
    let map = Banks::new(&views).unwrap();
    let mut ctl = Controller::new(Window::new(h.mmio(), NSCODE_BASE), cfg()).unwrap();
    ctl.start(&mut pmu, &h).unwrap();
    ctl.prepare(&map, &mut pmu, &h, request(1))
        .unwrap()
        .unwrap();
    h.with_device(|d, _| {
        d.cancel(1, true);
        d.inject(Injection::Status(1));
    });
    assert_eq!(ctl.exit(&map, &mut pmu, &h, 1, false), Err(Error::Gone));
    assert_eq!(ctl.pending(), Some(1));
    assert_eq!(ctl.state(), State::Returning);
    assert_eq!(
        ctl.prepare(&map, &mut pmu, &h, request(2)),
        Err(Invalid::State.into())
    );
    let out = ctl.exit(&map, &mut pmu, &h, 1, false).unwrap();
    assert!(out.cancelled);
    assert_eq!(ctl.idle(), 0);
    ctl.stop(&h).unwrap();
}

#[test]
fn an_unlatched_hint_or_wake_disable_cannot_advance_idle() {
    let h = world(Domain::Mfc);
    let mut pmu = pmu(&h);
    let views = banks(&h, |u| u == Unit::Interrupt);
    let map = Banks::new(&views).unwrap();
    let mut config = cfg();
    config.online = 1;
    let cpu = config.slots[0].cpu;
    let mut ctl = Controller::new(Window::new(h.mmio(), NSCODE_BASE), config).unwrap();
    ctl.start(&mut pmu, &h).unwrap();
    h.with_device(|d, _| {
        d.external(0, true);
        d.external(2, true);
        d.inject(Injection::Unlatched(cpu.inform.offset));
    });
    assert_eq!(
        ctl.prepare(&map, &mut pmu, &h, request(0)),
        Err(Fault::Readback(cpu.inform.offset).into())
    );
    assert_eq!(ctl.pending(), Some(0));
    assert!(ctl.exit(&map, &mut pmu, &h, 0, false).unwrap().cancelled);
    for reg in [
        cpu.inform,
        regs::WAKEUP_INT_EN,
        regs::WAKEUP_INT_EN.at(1, 32),
    ] {
        assert!(
            ctl.prepare(&map, &mut pmu, &h, request(0))
                .unwrap()
                .unwrap()
                .system
        );
        h.with_device(|d, _| d.inject(Injection::Unlatched(reg.offset)));
        assert_eq!(
            ctl.exit(&map, &mut pmu, &h, 0, false),
            Err(Fault::Readback(reg.offset).into())
        );
        assert_eq!(ctl.state(), State::Returning);
        let out = ctl.exit(&map, &mut pmu, &h, 0, true).unwrap();
        assert!(out.system && !out.cancelled);
        assert_eq!(ctl.idle(), 0);
        assert_eq!(cpu.hint(&pmu), Ok(Hint::C1));
    }
    ctl.stop(&h).unwrap();
}

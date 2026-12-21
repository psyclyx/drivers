//! Runtime and full power transitions through both embedded controllers.

#[path = "pm/collapse.rs"]
mod collapse;
mod common;

use common::*;
use hw::{Mmio, Window};
use scsi::cdb::opcode;
use sim::{DMA_BASE, Device, Sim, SimDma, SimMmio};
use ufs::{
    Controller, DevCmdSlot, DeviceInfo, Error, Fault, Invalid, LinkState, Queue, State, TaskList,
    TransferList,
    maintenance::{Background, BoosterAction, BoosterControl},
    platform::{IdleTimer, Platform},
    pm::{Phase, Ports, Session, Target},
    qcom::{Action, Gate, Qcom, Resources, regs as r},
    regs::REG_AUTO_HIBERNATE_IDLE_TIMER as AHIT,
    service::{Power, Slot},
    wire::{
        desc::{attr_idn as attr, flag_idn as flag},
        upiu::{TaskRequest, tm_function, wlun},
    },
};
use ufs_model::{
    Booster, Executed, Fault as Inject,
    exynos::{self as gs, ExynosModel},
    qcom::{self as qmp, QcomModel},
};

struct Live<T: Device, P, TM> {
    host: Controller<SimMmio<T>, P>,
    list: TransferList<SimMmio<T>, SimDma<T>>,
    dev: DevCmdSlot<SimDma<T>>,
    service: Slot<SimDma<T>>,
    tasks: TaskList<TM, SimDma<T>>,
    info: DeviceInfo,
}

type Cycle<'a, T, P, TM> = Session<'a, SimMmio<T>, P, SimDma<T>, TM>;

impl<T: Device, P: Platform<Sim<T>>, TM: Mmio> Live<T, P, TM> {
    fn start(
        s: &Sim<T>,
        mut host: Controller<SimMmio<T>, P>,
        mut tasks: TaskList<TM, SimDma<T>>,
    ) -> Self {
        let mut list = make_list(s, &host);
        let mut dev = make_dev(s, &host);
        let info = s
            .run(host.bring_up(s, &mut list, &mut dev, &mut tasks))
            .unwrap();
        let service = Slot::new(alloc(s, 4096));
        Self {
            host,
            list,
            dev,
            service,
            tasks,
            info,
        }
    }
    fn cycle<'a>(
        &'a mut self,
        target: Target,
        dirty: &'a [u8],
    ) -> ufs::Result<Cycle<'a, T, P, TM>> {
        let Self {
            host,
            list,
            dev,
            tasks,
            service,
            info,
        } = self;
        Session::new(
            Ports {
                host,
                list,
                dev,
                tasks,
                service,
                info,
            },
            target,
            dirty,
        )
    }
    fn verify(&mut self, s: &Sim<T>) {
        assert_eq!(self.host.state(), State::Operational);
        assert_eq!(self.host.link(), LinkState::Active);
        assert!(self.list.is_running() && self.tasks.is_running());
        assert!(self.service.pending().is_none() && self.dev.pending().is_none());
        round_trip(s, &mut self.list);
        let trace = s.records();
        assert_eq!(
            probe::audit::fences(&trace, ufs::regs::UFS).collect::<Vec<_>>(),
            []
        );
        assert_eq!(
            probe::audit::sync(&trace, ufs::regs::UFS).collect::<Vec<_>>(),
            []
        );
    }
}

type Host<R> = Live<QcomModel, Qcom<Window<QM>, R>, QM>;
fn started() -> (QSim, Host<impl Resources<Action>>) {
    let mut m = qmp::ModelConfig::default();
    m.host.lu0_blocks = 8;
    m.host.spec_version = 0x310;
    m.host.features.booster = Some(Booster {
        lun: None,
        units: 12,
        preserve: true,
        resize: false,
    });
    let mut cfg = qcom_cfg(&m);
    cfg.host.board.write_booster = true;
    let s = Sim::new(QcomModel::new(m), DMA_BASE);
    let c = qunipro(&s, cfg);
    let tasks = make_tasks(&s, &c);
    let live = Live::start(&s, c, tasks);
    (s, live)
}

fn commands(s: &QSim) -> Vec<(u8, u8)> {
    s.with_device(|m, _| {
        m.host()
            .executed()
            .iter()
            .filter_map(|event| match event {
                Executed::Scsi { lun, opcode, .. } => Some((*lun, *opcode)),
                _ => None,
            })
            .collect()
    })
}

#[test]
fn retained_sleep_flushes_first_and_handles_partial_lane_failures() {
    let (s, mut live) = started();
    round_trip(&s, &mut live.list);
    s.with_device(|m, _| {
        m.host_mut().clear_executed();
        m.inject(qmp::Fault::Resource(Action::Gate(Gate::Rx(1), false)));
    });
    let mut pm = live.cycle(Target::SLEEP, &[0]).unwrap();
    assert_eq!(s.run(pm.suspend(&s)), Err(Error::Device(Fault::Resource)));
    assert_eq!(pm.phase(), Phase::Park);
    assert_eq!(s.with_device(|m, _| m.gates().len()), 11);
    let report = s.run(pm.suspend(&s)).unwrap();
    assert!(!report.keep_vcc());
    assert_eq!(report.device, Power::Sleep);
    assert_eq!(pm.phase(), Phase::Suspended);
    let flush = (0, opcode::SYNCHRONIZE_CACHE);
    let power = (wlun::UFS_DEVICE, opcode::START_STOP);
    assert_eq!(commands(&s), [flush, power]);
    assert_eq!(s.mmio().read(AHIT), 0);
    assert_eq!(s.mmio().read(r::REG_UFS_CFG1) & r::DEV_REF_CLK_EN, 0);
    s.with_device(|m, _| {
        assert_eq!(m.gates().len(), 8);
        assert!(m.host().hibern8());
        assert_eq!(m.host().power_mode(), 2);
        assert_eq!(m.actions().last().unwrap().1, Action::Bandwidth(None));
        m.inject(qmp::Fault::Resource(Action::Gate(Gate::Tx(0), true)));
    });
    assert_eq!(s.run(pm.resume(&s)), Err(Error::Device(Fault::Resource)));
    assert_eq!(pm.phase(), Phase::Unpark);
    assert_eq!(s.with_device(|m, _| m.gates().len()), 9);
    assert!(s.run(pm.suspend(&s)).is_err());
    s.run(pm.resume(&s)).unwrap();
    assert!(!pm.restarted());
    assert_eq!(pm.phase(), Phase::Complete);
    assert_eq!(commands(&s), [flush, power, power]);
    assert_eq!(s.mmio().read(AHIT), IdleTimer::QCOM.raw());
    assert_ne!(s.mmio().read(r::REG_UFS_CFG1) & r::DEV_REF_CLK_EN, 0);
    s.with_device(|m, _| {
        assert_eq!(m.gates().len(), 12);
        assert_eq!(m.host().power_mode(), 1);
        assert!(!m.host().hibern8());
        let votes = m
            .actions()
            .iter()
            .rev()
            .filter(|(_, action)| matches!(action, Action::Bandwidth(Some(_))))
            .count();
        // PWM startup, HS and exactly one vote at wake.
        assert_eq!(votes, 3);
    });
    live.verify(&s);
}

#[test]
fn urgent_work_and_wb_flush_retain_vcc_without_a_power_command() {
    let (s, mut live) = started();
    live.host
        .set_runtime_phy(ufs::qcom::RuntimePhy::Collapse)
        .unwrap();
    let mut m = live
        .host
        .maintenance(&s, &mut live.dev, &mut live.list, &live.info)
        .unwrap();
    let buffer = s.run(m.write_booster()).unwrap().unwrap();
    s.run(m.set_booster(
        buffer,
        BoosterControl::Enabled {
            manual: true,
            hibern8: true,
        },
    ))
    .unwrap();
    for (urgent, available, expected, mode) in [
        (2, 10, BoosterAction::Idle, Power::Active),
        (0, 3, BoosterAction::Flush, Power::Active),
        (0, 4, BoosterAction::Idle, Power::Sleep),
        (3, 2, BoosterAction::Flush, Power::Active),
    ] {
        s.with_device(|m, _| {
            let d = m.host_mut();
            d.clear_executed();
            assert!(d.set_attribute(attr::EE_CONTROL, 0x100));
            assert!(d.set_attribute(attr::BKOPS_STATUS, urgent));
            assert!(d.set_attribute(attr::AVAIL_WB_BUFF_SIZE, available));
        });
        let target = Target::Sleep {
            background: Some(Background::default()),
            booster: Some(buffer),
        };
        let mut cycle = live.cycle(target, &[]).unwrap();
        let report = s.run(cycle.suspend(&s)).unwrap();
        assert_eq!(report.background, urgent >= 2);
        assert_eq!(report.booster, Some(expected));
        assert_eq!(report.device, mode);
        assert_eq!(commands(&s).is_empty(), report.keep_vcc());
        s.with_device(|m, _| {
            assert_eq!(m.gates(), []);
            assert_eq!(m.host().power_mode(), mode as u8);
            assert_eq!(m.host().flag(flag::BKOPS_EN), urgent >= 2);
        });
        s.run(cycle.resume(&s)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.host().power_mode(), 1);
            assert_eq!(m.host().attr(attr::EE_CONTROL), 0x100);
            assert!(!m.host().flag(flag::BKOPS_EN));
        });
    }
    live.verify(&s);
}

#[test]
fn cold_restart_reenumerates_and_restores_enabled_background_policy() {
    let (s, mut live) = started();
    let original = live.info;
    s.run(
        live.host
            .maintenance(&s, &mut live.dev, &mut live.list, &live.info)
            .unwrap()
            .set_auto_bkops(true),
    )
    .unwrap();
    let mut cycle = live.cycle(Target::PowerDown, &[0]).unwrap();
    let report = s.run(cycle.suspend(&s)).unwrap();
    assert_eq!(report.device, Power::PowerDown);
    s.with_device(|m, _| {
        assert_eq!(m.host().power_mode(), 3);
        assert!(!m.host().flag(flag::BKOPS_EN));
        assert_eq!(m.gates(), []);
    });
    s.run(cycle.resume(&s)).unwrap();
    assert!(cycle.restarted());
    s.with_device(|m, _| {
        assert_eq!(m.host().power_mode(), 1);
        assert!(m.host().flag(flag::BKOPS_EN));
    });
    assert_eq!(live.info, original);
    live.verify(&s);
}

#[test]
fn explicit_pma_sleep_and_cold_start_restore_exynos_nexus() {
    let mut m = gs::ModelConfig::default();
    m.host.lu0_blocks = 8;
    let cfg = exynos_cfg(&m);
    let s = Sim::new(ExynosModel::new(m), DMA_BASE);
    let c = exynos(&s, cfg);
    let tasks = exynos_tasks(&s, &c);
    let mut live = Live::start(&s, c, tasks);
    for target in [Target::SLEEP, Target::PowerDown] {
        let mut cycle = live.cycle(target, &[0]).unwrap();
        let report = s.run(cycle.suspend(&s)).unwrap();
        let retained = target == Target::SLEEP;
        s.with_device(|m, _| {
            assert_eq!(m.phy_powered(), retained);
            assert_eq!(m.host().hibern8(), retained);
            assert_eq!(m.host().power_mode(), report.device as u8);
        });
        s.run(cycle.resume(&s)).unwrap();
        assert_ne!(cycle.restarted(), retained);
        assert_eq!(s.mmio().read(AHIT), 0);
        s.run(live.host.lu_reset(&s, &mut live.tasks, 0)).unwrap();
        live.verify(&s);
    }
}

#[test]
fn reject_malformed_lu_sets_and_unreaped_commands_before_handover() {
    let (s, mut live) = started();
    for dirty in [&[0, 0][..], &[wlun::UFS_DEVICE], &[32]] {
        assert!(matches!(
            live.cycle(Target::SLEEP, dirty),
            Err(Error::Invalid(Invalid::Unit(_)))
        ));
    }
    let tag = live.list.reserve().unwrap();
    let busy = Error::Device(Fault::Busy);
    assert_eq!(live.cycle(Target::PowerDown, &[]).err(), Some(busy));
    live.list.release(tag);
    let req = TaskRequest {
        lun: 0,
        task_tag: 0,
        function: tm_function::QUERY_TASK,
        target_tag: 1,
        param3: 0,
    };
    let slot = live.tasks.issue(&s, req).unwrap();
    s.advance(ms(5));
    assert_eq!(live.cycle(Target::SLEEP, &[]).err(), Some(busy));
    live.tasks.take(&s, slot).unwrap();
    assert_eq!(commands(&s), []);
    s.with_device(|m, _| m.vanish());
    assert_eq!(live.cycle(Target::PowerDown, &[]).err(), Some(Error::Gone));
}

#[test]
fn cancelled_flush_and_query_keep_dma_owned_until_confirmed_stop() {
    let (s, mut live) = started();
    for dirty in [&[0][..], &[]] {
        s.with_device(|m, _| m.host_mut().inject(Inject::Hold));
        let mut cycle = live.cycle(Target::PowerDown, dirty).unwrap();
        assert!(s.run_within(ms(1), cycle.suspend(&s)).is_none());
        assert_eq!(cycle.phase(), Phase::Prepare);
        assert!(cycle.pending());
        assert_eq!(s.run(cycle.suspend(&s)), Err(Error::Device(Fault::Busy)));
        s.run(cycle.recover(&s)).unwrap();
        assert!(!cycle.pending());
        assert_eq!(cycle.phase(), Phase::Complete);
        live.verify(&s);
    }
}

#[test]
fn lost_start_stop_ack_requires_a_cold_link_retry() {
    use ufs::wire::uic::opcode::DME_LINK_STARTUP;
    for (target, mode) in [
        (Target::SLEEP, Power::Sleep),
        (Target::PowerDown, Power::PowerDown),
    ] {
        let (s, mut live) = started();
        s.with_device(|m, _| {
            m.host_mut().clear_executed();
            m.host_mut().inject(Inject::LosePowerAck);
        });
        let mut cycle = live.cycle(target, &[]).unwrap();
        assert_eq!(s.run_within(ms(2), cycle.suspend(&s)), None);
        assert_eq!(cycle.phase(), Phase::Reset);
        assert!(cycle.pending());
        assert_eq!(s.with_device(|m, _| m.host().power_mode()), mode as u8);
        s.run(cycle.recover(&s)).unwrap();
        assert_eq!(cycle.phase(), Phase::Complete);
        s.with_device(|m, _| {
            let n = m
                .host()
                .executed()
                .iter()
                .filter(|e| {
                    matches!(
                        e,
                        Executed::Uic {
                            opcode: DME_LINK_STARTUP,
                            ..
                        }
                    )
                })
                .count();
            assert_eq!(n, 2);
            assert_eq!(m.host().power_mode(), Power::Active as u8);
        });
        assert_eq!(commands(&s), [(wlun::UFS_DEVICE, opcode::START_STOP)]);
        live.verify(&s);
    }
}

#[test]
fn interrupted_mask_write_and_power_transitions_require_explicit_repair() {
    let (s, mut live) = started();
    s.with_device(|m, _| {
        let host = m.host_mut();
        assert!(host.set_attribute(attr::BKOPS_STATUS, 3));
        assert!(host.set_attribute(attr::EE_CONTROL, 0x104));
        host.inject(Inject::LoseAttributeAck(attr::EE_CONTROL));
    });
    let target = Target::Sleep {
        background: Some(Background::default()),
        booster: None,
    };
    let mut cycle = live.cycle(target, &[]).unwrap();
    assert!(s.run_within(ms(2), cycle.suspend(&s)).is_none());
    assert!(cycle.pending());
    assert_eq!(s.with_device(|m, _| m.host().attr(attr::EE_CONTROL)), 0x100);
    s.run(cycle.recover(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.host().attr(attr::EE_CONTROL)), 0x104);
    assert!(!s.with_device(|m, _| m.host().flag(flag::BKOPS_EN)));
    for fault in [
        Inject::CheckCondition(5, 0x24, 0),
        Inject::HibernFail,
        Inject::HibernExitFail,
    ] {
        s.with_device(|m, _| m.host_mut().inject(fault));
        let mut cycle = live.cycle(Target::SLEEP, &[]).unwrap();
        let result = s.run(cycle.suspend(&s));
        if fault == Inject::HibernExitFail {
            result.unwrap();
            assert!(s.run(cycle.resume(&s)).is_err());
        } else {
            assert!(result.is_err());
        }
        assert_eq!(cycle.phase(), Phase::Reset);
        let before = commands(&s);
        assert!(s.run(cycle.resume(&s)).is_err());
        assert!(s.run(cycle.suspend(&s)).is_err());
        assert_eq!(commands(&s), before);
        s.run(cycle.recover(&s)).unwrap();
        live.verify(&s);
    }
}

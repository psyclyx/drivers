//! Runtime collapse of only the QMP analogue block in retained Hibern8.

use super::*;
use hw::{Bound, time::us};
use ufs::{
    Wait,
    qcom::{RuntimePhy, phy::regs as p},
    regs::{Hce, REG_CONTROLLER_ENABLE},
};

const BASE: [Gate; 8] = [
    Gate::Analog,
    Gate::Pll,
    Gate::Interface,
    Gate::ReferenceSource,
    Gate::ReferenceParent,
    Gate::Reference,
    Gate::Auxiliary,
    Gate::Pad,
];

fn attached() -> (QSim, Host<impl Resources<Action>>) {
    let mut model = qmp::ModelConfig {
        ice: Some(qcom_ice_model::ModelConfig::default()),
        ..qmp::ModelConfig::default()
    };
    model.host.lanes = 1;
    model.host.lu0_blocks = 8;
    let mut cfg = qcom_cfg(&model);
    cfg.timeouts.pcs = Bound::new(us(300), us(10));
    let s = Sim::new(QcomModel::new(model), DMA_BASE);
    let mut c = with_ice(&s, cfg).unwrap();
    assert_eq!(c.platform().runtime_phy(), RuntimePhy::Retain);
    c.set_runtime_phy(RuntimePhy::CollapseKeepPad).unwrap();
    let tasks = make_tasks(&s, &c);
    let live = Live::start(&s, c, tasks);
    (s, live)
}

fn retained_host(s: &QSim, active: bool) {
    let hce = s.mmio().read(REG_CONTROLLER_ENABLE);
    assert!(hce.is_set(Hce::HCE) && hce.is_set(Hce::CGE));
    assert_eq!(
        s.mmio().read(r::REG_UFS_CFG1) & r::DEV_REF_CLK_EN != 0,
        active
    );
    s.with_device(|m, _| {
        assert_eq!(m.starts(), 1);
        assert_eq!(m.host().hibern8(), !active);
    });
}

fn actions(s: &QSim, start: usize) -> Vec<Action> {
    s.with_device(|m, _| m.actions()[start..].iter().map(|&(_, op)| op).collect())
}

#[test]
fn successive_collapse_reuses_calibration_ice_and_dma() {
    let (s, mut live) = attached();
    let phy = Window::new(s.mmio(), qmp::PHY);
    for policy in [
        RuntimePhy::CollapseKeepPad,
        RuntimePhy::Collapse,
        RuntimePhy::Retain,
    ]
    .repeat(2)
    {
        live.host.set_runtime_phy(policy).unwrap();
        let mode = *live.host.pwr_info();
        let before = s.trace().len();
        let mut pm = live.cycle(Target::SLEEP, &[0]).unwrap();
        let begin = s.with_device(|m, _| m.actions().len());
        let report = s.run(pm.suspend(&s)).unwrap();
        assert_eq!(report.device, Power::Sleep);
        retained_host(&s, false);
        let keep: &[Gate] = match policy {
            RuntimePhy::Retain => &BASE,
            RuntimePhy::Collapse => &[],
            RuntimePhy::CollapseKeepPad => &[Gate::Pad],
        };
        let expected = BASE
            .iter()
            .copied()
            .filter(|g| !keep.contains(g))
            .chain([Gate::Rx(0), Gate::Tx(0)]);
        let stopped = expected
            .clone()
            .rev()
            .map(|g| Action::Gate(g, false))
            .chain([Action::Bandwidth(None)])
            .collect::<Vec<_>>();
        assert_eq!(actions(&s, begin), stopped);
        s.with_device(|m, _| assert_eq!(m.gates(), keep));
        for reg in [p::UFS_PHY_POWER_DOWN_CONTROL, p::UFS_PHY_PCS_READY_STATUS] {
            assert_eq!(phy.read(reg) & 1, u32::from(policy == RuntimePhy::Retain));
        }
        s.run(pm.resume(&s)).unwrap();
        assert!(!pm.restarted());
        retained_host(&s, true);
        assert_eq!(phy.read(p::UFS_PHY_POWER_DOWN_CONTROL) & 1, 1);
        assert_eq!(phy.read(p::UFS_PHY_PCS_READY_STATUS) & 1, 1);
        let wake = core::iter::once(Action::Bandwidth(Some(mode)))
            .chain(expected.map(|g| Action::Gate(g, true)))
            .collect::<Vec<_>>();
        assert_eq!(actions(&s, begin + stopped.len()), wake);
        // Every opt-in collapse has just two analogue edges. Neither
        // starting the symbol clocks nor retention writes power control.
        let changes = writes(
            &s.trace()[before..],
            qmp::PHY + p::UFS_PHY_POWER_DOWN_CONTROL.offset,
        )
        .into_iter()
        .map(|(_, v)| v)
        .collect::<Vec<_>>();
        let edges: &[u64] = if policy == RuntimePhy::Retain {
            &[]
        } else {
            &[0, 1]
        };
        assert_eq!(changes, edges);
        live.verify(&s);
    }
    s.run(live.host.hibern8_enter(&s)).unwrap();
    let begin = s.with_device(|m, _| m.actions().len());
    assert_eq!(
        live.host.set_runtime_phy(RuntimePhy::Collapse),
        Err(Error::Invalid(Invalid::LinkState))
    );
    assert_eq!(live.host.platform().runtime_phy(), RuntimePhy::Retain);
    assert_eq!(actions(&s, begin), []);
    s.run(live.host.hibern8_exit(&s)).unwrap();
}

#[test]
fn retry_or_reverse_a_partially_committed_collapse() {
    let (s, mut live) = attached();
    for (i, gate) in BASE.into_iter().enumerate() {
        let policy = if gate == Gate::Pad {
            RuntimePhy::Collapse
        } else {
            RuntimePhy::CollapseKeepPad
        };
        live.host.set_runtime_phy(policy).unwrap();
        for abort in [true, false] {
            let mut pm = live.cycle(Target::SLEEP, &[]).unwrap();
            s.with_device(|m, _| m.inject(qmp::Fault::Resource(Action::Gate(gate, false))));
            assert_eq!(s.run(pm.suspend(&s)), Err(Error::Device(Fault::Resource)));
            assert_eq!(pm.phase(), Phase::Park);
            retained_host(&s, false);
            s.with_device(|m, _| assert_eq!(&m.gates()[..=i], &BASE[..=i]));
            if !abort {
                s.run(pm.suspend(&s)).unwrap();
                s.with_device(|m, _| m.inject(qmp::Fault::Resource(Action::Gate(gate, true))));
                assert_eq!(s.run(pm.resume(&s)), Err(Error::Device(Fault::Resource)));
                assert_eq!(pm.phase(), Phase::Unpark);
                retained_host(&s, false);
                s.with_device(|m, _| assert_eq!(&m.gates()[..i], &BASE[..i]));
            }
            s.run(pm.resume(&s)).unwrap();
            assert!(!pm.restarted());
            retained_host(&s, true);
        }
    }
    live.verify(&s);
}

#[test]
fn collapse_readback_and_vote_errors_keep_a_retryable_prefix() {
    let (s, mut live) = attached();
    let mut pm = live.cycle(Target::SLEEP, &[]).unwrap();
    s.with_device(|m, _| m.inject(qmp::Fault::Power(false)));
    assert_eq!(s.run(pm.suspend(&s)), Err(Error::Device(Fault::Resource)));
    s.with_device(|m, _| {
        assert_eq!(m.gates(), BASE);
        m.inject(qmp::Fault::Resource(Action::Bandwidth(None)));
    });
    assert_eq!(s.run(pm.suspend(&s)), Err(Error::Device(Fault::Resource)));
    let begin = s.with_device(|m, _| {
        assert_eq!(m.gates(), [Gate::Pad]);
        m.actions().len()
    });
    s.run(pm.suspend(&s)).unwrap();
    assert_eq!(actions(&s, begin), [Action::Bandwidth(None)]);
    s.with_device(|m, _| m.inject(qmp::Fault::Power(true)));
    assert_eq!(s.run(pm.resume(&s)), Err(Error::Device(Fault::Resource)));
    retained_host(&s, false);
    s.with_device(|m, _| assert_eq!(m.gates(), [Gate::Analog, Gate::Pad]));
    s.run(pm.resume(&s)).unwrap();
    retained_host(&s, true);
    live.verify(&s);
}

#[test]
fn cancelled_relock_after_collapse_does_not_start_symbol_clocks() {
    for restart in [false, true] {
        let (s, mut live) = attached();
        let mut pm = live.cycle(Target::SLEEP, &[]).unwrap();
        s.run(pm.suspend(&s)).unwrap();
        s.with_device(|m, _| m.inject(qmp::Fault::Pcs));
        assert_eq!(s.run_within(us(20), pm.resume(&s)), None);
        assert_eq!(pm.phase(), Phase::Unpark);
        assert!(matches!(
            s.run(pm.resume(&s)),
            Err(Error::Timeout {
                waiting_for: Wait::Pcs,
                ..
            })
        ));
        retained_host(&s, false);
        s.with_device(|m, _| {
            assert_eq!(m.gates(), BASE);
            m.clear_faults();
        });
        if restart {
            s.run(pm.recover(&s)).unwrap();
        } else {
            s.run(pm.resume(&s)).unwrap();
        }
        assert_eq!(pm.restarted(), restart);
        assert_eq!(s.with_device(|m, _| m.starts()), 1 + usize::from(restart));
        live.verify(&s);
    }
}

// A regulator or clock change committed before the provider yielded.
// The first attempt to undo each interrupted change also fails.
struct Slow<F> {
    sim: QSim,
    forward: F,
    delayed: usize,
    repair: bool,
}

impl<F: FnMut(Action) -> ufs::Result<()>> Resources<Action> for Slow<F> {
    async fn apply(&mut self, op: Action) -> ufs::Result<()> {
        (self.forward)(op)?;
        if matches!(
            (self.delayed, op),
            (0, Action::Gate(Gate::Auxiliary, false)) | (1, Action::Gate(Gate::Analog, true))
        ) {
            self.delayed += 1;
            self.repair = true;
            hw::wait::delay(&self.sim, hw::time::ms(200)).await;
        }
        Ok(())
    }
    async fn recover(&mut self, op: Action) -> ufs::Result<()> {
        hw::wait::delay(&self.sim, us(50)).await;
        if core::mem::take(&mut self.repair) {
            return Err(Fault::Resource.into());
        }
        let Action::Gate(g, on) = op else {
            panic!("unexpected pending resource {op:?}")
        };
        (self.forward)(Action::Gate(g, !on))
    }
}

#[test]
fn cancelled_supply_edges_during_collapse_are_reconciled_before_retry() {
    let mut model = qmp::ModelConfig::default();
    model.host.lu0_blocks = 8;
    let cfg = qcom_cfg(&model);
    let s = Sim::new(QcomModel::new(model), DMA_BASE);
    let provider = Slow {
        sim: s.clone(),
        forward: QcomModel::provider(&s),
        delayed: 0,
        repair: false,
    };
    let mut c =
        Controller::new_qcom(s.mmio(), Window::new(s.mmio(), qmp::PHY), provider, cfg).unwrap();
    c.set_runtime_phy(RuntimePhy::CollapseKeepPad).unwrap();
    let tasks = make_tasks(&s, &c);
    let mut live = Live::start(&s, c, tasks);
    let mut pm = live.cycle(Target::SLEEP, &[0]).unwrap();
    assert_eq!(s.run_within(hw::time::ms(100), pm.suspend(&s)), None);
    assert_eq!(pm.phase(), Phase::Park);
    assert_eq!(s.run_within(us(10), pm.suspend(&s)), None);
    assert_eq!(s.run(pm.suspend(&s)), Err(Error::Device(Fault::Resource)));
    s.with_device(|m, _| assert_eq!(m.gates().last(), Some(&Gate::Pad)));
    s.run(pm.suspend(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.gates(), [Gate::Pad]));
    assert_eq!(s.run_within(hw::time::ms(100), pm.resume(&s)), None);
    assert_eq!(pm.phase(), Phase::Unpark);
    assert_eq!(s.run_within(us(10), pm.resume(&s)), None);
    assert_eq!(s.run(pm.resume(&s)), Err(Error::Device(Fault::Resource)));
    s.with_device(|m, _| assert_eq!(m.gates(), [Gate::Analog, Gate::Pad]));
    s.run(pm.resume(&s)).unwrap();
    assert!(!pm.restarted());
    assert_eq!(live.host.platform().resources().delayed, 2);
    live.verify(&s);
}

#[test]
fn cold_recovery_after_collapse_reuses_then_drops_the_pad_once() {
    let (s, mut live) = attached();
    let mut pm = live.cycle(Target::SLEEP, &[]).unwrap();
    s.run(pm.suspend(&s)).unwrap();
    s.with_device(|m, _| m.inject(qmp::Fault::Resource(Action::Gate(Gate::Analog, true))));
    assert_eq!(s.run(pm.resume(&s)), Err(Error::Device(Fault::Resource)));
    s.with_device(|m, _| assert_eq!(m.gates(), [Gate::Pad]));
    s.run(pm.recover(&s)).unwrap();
    assert!(pm.restarted());
    live.verify(&s);
    let mut pm = live.cycle(Target::PowerDown, &[0]).unwrap();
    s.run(pm.suspend(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.gates(), []);
        let pad = m
            .actions()
            .iter()
            .filter_map(|(_, action)| match action {
                Action::Gate(Gate::Pad, on) => Some(*on),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(pad, [true, false]);
    });
}

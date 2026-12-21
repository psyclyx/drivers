//! Lost clock acknowledgements under a quiescent QUniPro link.

use super::*;
use core::cell::Cell;
use hw::Window;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Fail {
    None,
    Vote,
    Repair,
    Delay,
}

struct Clock<'a, F> {
    s: &'a QSim,
    observe: F,
    fail: &'a Cell<Fail>,
    rollback: Option<Rates>,
    repairs: u32,
}

impl<F: FnMut(Action) -> ufs::Result<()>> Resources<Action> for Clock<'_, F> {
    async fn apply(&mut self, op: Action) -> ufs::Result<()> {
        let old = self.s.with_device(|m, _| m.rates());
        (self.observe)(op)?;
        if matches!(op, Action::Rates(_)) && self.fail.get() != Fail::None {
            // Both clocks changed, but the transport loses the reply.
            self.rollback = Some(old);
            if self.fail.get() == Fail::Delay {
                hw::wait::delay(self.s, ms(100)).await;
            }
            return Err(Fault::Resource.into());
        }
        Ok(())
    }
    fn needs_recovery(&self, _op: Action) -> bool {
        self.rollback.is_some()
    }

    async fn recover(&mut self, op: Action) -> ufs::Result<()> {
        assert!(matches!(op, Action::Rates(_)));
        assert!(self.s.with_device(|m, _| m.host().hibern8()));
        self.repairs += 1;
        if self.fail.get() == Fail::Repair {
            return Err(Fault::Resource.into());
        }
        if self.fail.get() == Fail::Delay {
            hw::wait::delay(self.s, ms(100)).await;
        }
        (self.observe)(Action::Rates(self.rollback.unwrap()))?;
        self.rollback = None;
        Ok(())
    }
}

fn world<'a>(
    s: &'a QSim,
    fail: &'a Cell<Fail>,
) -> QCtrl<Clock<'a, impl FnMut(Action) -> ufs::Result<()>>> {
    let cfg = s.with_device(|m, _| qcom_cfg(m.config()));
    let clock = Clock {
        s,
        observe: QcomModel::provider(s),
        fail,
        rollback: None,
        repairs: 0,
    };
    Controller::new_qcom(s.mmio(), Window::new(s.mmio(), PHY), clock, cfg).unwrap()
}

#[test]
fn rejected_rate_vote_repairs_the_provider_before_waking() {
    let s = Sim::new(QcomModel::new(Model::default()), DMA_BASE);
    let fail = Cell::new(Fail::None);
    let mut c = world(&s, &fail);
    start(&s, &mut c).unwrap();
    let high = c.platform().rates();
    s.run(c.scale_clocks(&s, LOW)).unwrap();
    fail.set(Fail::Vote);
    assert_eq!(
        s.run(c.scale_clocks(&s, high)),
        Err(Error::Device(Fault::Resource))
    );
    assert_eq!(c.platform().resources().repairs, 1);
    assert_eq!(c.platform().pending_resource(), None);
    assert_eq!(c.link(), LinkState::Active);
    assert_eq!(c.platform().rates(), LOW);
    assert_eq!(s.with_device(|m, _| m.rates()), LOW);
    assert_eq!(s.mmio().read(r::REG_UFS_SYS1CLK_1US), 60);
    assert_eq!(s.mmio().read(AHIT), IdleTimer::QCOM.raw());
}

#[test]
fn failed_or_cancelled_repair_keeps_the_link_parked_until_confirmation() {
    use ufs::wire::uic::opcode::{DME_HIBER_ENTER, DME_HIBER_EXIT};
    for cancel in [false, true] {
        let mut m = Model::default();
        m.host.lu0_blocks = 8;
        let s = Sim::new(QcomModel::new(m), DMA_BASE);
        let fail = Cell::new(Fail::None);
        let mut c = world(&s, &fail);
        let mut list = make_list(&s, &c);
        let mut dev = make_dev(&s, &c);
        let mut tasks = make_tasks(&s, &c);
        s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
            .unwrap();
        let high = c.platform().rates();
        if !cancel {
            s.run(c.scale_clocks(&s, LOW)).unwrap();
        }
        let prior = c.platform().rates();
        let target = if cancel { LOW } else { high };
        s.with_device(|m, _| m.host_mut().clear_executed());
        if cancel {
            fail.set(Fail::Delay);
            assert_eq!(s.run_within(ms(10), c.scale_clocks(&s, target)), None);
        } else {
            fail.set(Fail::Repair);
            assert_eq!(
                s.run(c.scale_clocks(&s, target)),
                Err(Fault::Resource.into())
            );
        }
        assert!(c.platform().rate_pending());
        assert_eq!(c.link(), LinkState::Hibern8);
        assert_eq!(s.mmio().read(AHIT), 0);
        assert_eq!(c.platform().rates(), prior);
        assert_eq!(s.with_device(|m, _| m.rates()), target);
        assert_eq!(
            s.run(c.hibern8_exit(&s)),
            Err(Invalid::ResourcePending.into())
        );
        fail.set(Fail::Delay);
        let accesses = s.trace().len();
        assert_eq!(s.run_within(ms(10), c.scale_clocks(&s, target)), None);
        assert_eq!(s.trace().len(), accesses);
        assert_eq!(c.platform().pending_resource(), Some(Action::Rates(target)));
        fail.set(Fail::None);
        let requested = if cancel { target } else { prior };
        if !cancel {
            s.run(c.recover_resources(&s)).unwrap();
            assert_eq!(c.platform().pending_resource(), None);
            assert!(c.platform().rate_pending());
            assert_eq!(
                s.run(c.hibern8_exit(&s)),
                Err(Invalid::ResourcePending.into())
            );
        }
        s.run(c.scale_clocks(&s, requested)).unwrap();
        assert_eq!(c.platform().rates(), requested);
        assert!(!c.platform().rate_pending());
        assert_eq!(s.mmio().read(AHIT), IdleTimer::QCOM.raw());
        assert_eq!(c.link(), LinkState::Active);
        s.with_device(|m, _| {
            assert_eq!(m.rates(), requested);
            assert_eq!(m.starts(), 1);
            let power = m
                .host()
                .executed()
                .iter()
                .filter_map(|e| match *e {
                    ufs_model::Executed::Uic { opcode, .. }
                        if [DME_HIBER_ENTER, DME_HIBER_EXIT].contains(&opcode) =>
                    {
                        Some(opcode)
                    }
                    _ => None,
                })
                .collect::<Vec<_>>();
            assert_eq!(power, [DME_HIBER_ENTER, DME_HIBER_EXIT]);
        });
        round_trip(&s, &mut list);
    }
}

#[test]
fn interrupted_uic_timer_command_blocks_direct_wake_until_reset() {
    let mut model = Model::default();
    model.host.lu0_blocks = 8;
    model.host.uic_latency = us(80);
    let cfg = qcom_cfg(&model);
    let s = Sim::new(QcomModel::new(model), DMA_BASE);
    let mut c = qunipro(&s, cfg);
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = make_tasks(&s, &c);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    // HIBERN8_ENTER has completed and the DME_GET is still outstanding.
    assert_eq!(s.run_within(us(120), c.scale_clocks(&s, LOW)), None);
    assert_eq!(c.link(), LinkState::Hibern8);
    assert!(!c.platform().rate_pending());
    assert_eq!(s.run(c.hibern8_exit(&s)), Err(Invalid::LinkState.into()));
    assert_eq!(
        s.run(c.scale_clocks(&s, LOW)),
        Err(Invalid::LinkState.into())
    );
    s.run(c.reset_and_restore(&s, &mut list, &mut dev, &mut tasks, &mut |_| {}))
        .unwrap();
    s.run(c.scale_clocks(&s, LOW)).unwrap();
    round_trip(&s, &mut list);
}

#[test]
fn shutdown_reconciles_a_lost_rate_reply_without_waking_the_link() {
    let s = Sim::new(QcomModel::new(Model::default()), DMA_BASE);
    let fail = Cell::new(Fail::None);
    let mut c = world(&s, &fail);
    let mut list = make_list(&s, &c);
    let mut dev = make_dev(&s, &c);
    let mut tasks = make_tasks(&s, &c);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    let prior = c.platform().rates();
    fail.set(Fail::Delay);
    assert_eq!(s.run_within(ms(10), c.scale_clocks(&s, LOW)), None);
    assert!(c.platform().rate_pending());
    fail.set(Fail::None);
    s.run(c.power_off(&s)).unwrap();
    assert_eq!(c.link(), LinkState::Off);
    assert_eq!(c.platform().pending_resource(), None);
    assert!(!c.platform().rate_pending());
    assert_eq!(s.with_device(|m, _| m.rates()), prior);
    s.run(c.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    assert_eq!(c.platform().rates(), prior);
    assert_eq!(c.link(), LinkState::Active);
}

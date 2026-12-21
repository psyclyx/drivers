//! Sharing, stalls and FIFO fault isolation.
use csi2::{Lanes, Phy};
use qcom_ppi::Config;
use qcom_ppi_model::{ModelConfig, PpiModel};
use sim::DMA_BASE;
fn cfg() -> Config {
    Config::new(Lanes::new(Phy::Cphy, &[1, 0]).unwrap())
}
fn world() -> Sim<PpiModel> {
    Sim::new(PpiModel::new(ModelConfig::default()), DMA_BASE)
}

use hw::{
    Bound,
    time::{ms, us},
};
use qcom_ppi::{Controller, Error, Fault, Invalid, Irq, State, Unsupported, Wait, regs};
use qcom_ppi_model::Fault as Injection;
use sim::Sim;

#[test]
fn modes_forward_all_fifos_and_preserve_pending_claims() {
    for (phy, order, word) in [
        (Phy::Dphy, &[0, 1, 2, 3][..], 0x70),
        (Phy::Cphy, &[1], 0x73),
    ] {
        let s = world();
        let cfg = Config::new(Lanes::new(phy, order).unwrap());
        let mut c = Controller::new(s.mmio(), cfg).unwrap();
        assert_eq!(s.records().len(), 0);
        s.run(c.acquire(&s)).unwrap();
        assert_eq!(c.version(), Some(regs::V100));
        s.with_device(|m, _| {
            assert_eq!(m.phy(), Some(phy));
            assert_eq!(m.word(regs::MODULE_CFG), word);
            for i in 0..3 {
                assert_eq!(m.push(i, 11), 11);
            }
        });
        let n = s.records().len();
        s.run(c.acquire(&s)).unwrap();
        assert_eq!(c.users(), 2);
        assert_eq!(s.run(c.stop(&s)), Err(Invalid::Busy(2).into()));
        s.run(c.release(&s)).unwrap();
        assert_eq!(s.records().len(), n);
        s.with_device(|m, _| {
            assert_eq!(m.resets(), 1);
            for i in 0..3 {
                assert_eq!(m.pop(i, 12), 11);
            }
        });
        s.run(c.release(&s)).unwrap();
        assert_eq!(c.users(), 0);
        assert_eq!(c.state(), State::Stopped);
        s.with_device(|m, _| assert_eq!(m.phy(), None));
        assert_eq!(s.run(c.release(&s)), Err(Invalid::State.into()));
    }
}

#[test]
fn overflow_disables_all_links_and_recovery_preserves_consumers() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    let handle = c.irq_handle();
    s.run(c.start(&s)).unwrap();
    s.run(c.acquire(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.push(0, 20), 16);
        assert_eq!(m.push(2, 16), 16);
        assert_eq!(m.push(2, 1), 0);
        m.inject(Injection::Status(1));
    });
    assert!(s.irq_asserted());
    let irq = handle.take_irq();
    assert_eq!(irq, Ok(Irq::RESET | Irq::FIFO0 | Irq::FIFO2));
    assert!(!s.irq_asserted());
    assert_eq!(c.on_irq(&s, irq), Err(Fault::Overflow(5).into()));
    assert_eq!(s.with_device(|m, _| m.phy()), None);
    assert_eq!(c.state(), State::Failed);
    s.run(c.recover(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.pop(2, 10)), 0);
    assert_eq!(c.take_overflows(), 5);
    assert_eq!(c.take_overflows(), 0);
    assert_eq!(c.users(), 2);
    assert_eq!(c.poll(&s), Ok(Irq::NONE));
}

#[test]
fn stale_reset_status_cannot_hide_stuck_device() {
    let s = world();
    let mut cfg = cfg();
    cfg.timeouts.reset = Bound::new(ms(2), ms(1));
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.with_device(|m, _| {
        m.inject(Injection::Status(1));
        m.inject(Injection::Stuck);
    });
    assert!(matches!(
        s.run_within(ms(5), c.start(&s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        }))
    ));
    assert_eq!(c.users(), 0);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Stuck));
    assert!(s.run(c.stop(&s)).is_err());
    assert_eq!(c.users(), 1);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.release(&s)).unwrap();
    assert_eq!(c.users(), 0);
}

#[test]
fn bad_version_readback_and_removal() {
    let s = world();
    let mut expected = cfg();
    expected.expected = Some(99);
    let mut wrong = Controller::new(s.mmio(), expected).unwrap();
    assert_eq!(
        s.run(wrong.start(&s)),
        Err(Unsupported::Version(regs::V100).into())
    );
    assert_eq!(s.with_device(|m, _| m.resets()), 0);
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.with_device(|m, _| m.inject(Injection::Discard));
    assert_eq!(s.run(c.start(&s)), Err(Fault::Config(0).into()));
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(s.run(c.recover(&s)), Err(Error::Gone));
}

#[test]
fn interrupted_final_release_is_retryable() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    assert!(s.run_within(us(10), c.release(&s)).is_none());
    assert_eq!(c.state(), State::Resetting);
    assert_eq!(c.users(), 1);
    s.run(c.release(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

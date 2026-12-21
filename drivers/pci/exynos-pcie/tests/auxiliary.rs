//! Firmware-mediated PMU isolation and a second one-lane PMA window.
mod common;
use common::{S, idle, world};
use exynos_pcie::{
    Error, Resource, Timeouts,
    phy::{Auxiliary, AuxiliaryState, Pmu},
    regs::{pma, udbg},
};
use exynos_pcie_model::{PMA, UDBG, resources};
use exynos_pmu::{
    Controller as Syscon,
    regs::{PCIE1_PHY_CONTROL, PCIE2_PHY_CONTROL},
};
use exynos_pmu_model::{CONFIG, Firmware, PmuModel};
use hw::{Mmio, time::us};
use probe::{Faulty, Record, Removal, audit};
use sim::{DMA_BASE, Sim};

const PLL: usize = UDBG + udbg::CONTROL.offset;
const CONTROL: Pmu = Pmu(PCIE2_PHY_CONTROL);
const RESOURCES: [Resource; 4] = [
    Resource::Domain,
    Resource::Bypass,
    Resource::Clocks,
    Resource::PhyClocks,
];

fn fixture() -> (S, Sim<PmuModel>) {
    let (s, _) = world();
    let pmu = Sim::new(PmuModel::default(), DMA_BASE);
    pmu.with_device(|m, _| m.set(PCIE2_PHY_CONTROL, 0x600));
    for r in RESOURCES {
        assert!(s.run(resources(&s)(r, true)));
    }
    let regs = s.mmio();
    regs.window(PMA).write(pma::REFCLK, 0x8f);
    regs.window(PLL).write(udbg::AUX_CONTROL, udbg::Clock(0x21));
    s.clear_trace();
    (s, pmu)
}
fn close(s: &S) {
    for r in RESOURCES.into_iter().rev() {
        assert!(s.run(resources(s)(r, false)));
    }
    idle(s);
}

#[test]
fn park_and_isolate_at_every_mmio_access() {
    let run = |k| {
        let (s, pmu) = fixture();
        let mut ctrl = Syscon::new(pmu.mmio(), Firmware(&pmu), CONFIG);
        let removal = Removal::after(k);
        let regs = Faulty::new(s.mmio(), &removal);
        let mut aux = Auxiliary::new(regs.window(PMA), regs.window(PLL), CONTROL);
        let result = s.run(aux.park(&s, &mut ctrl, &Timeouts::LINUX));
        if removal.lost_reads() != 0 {
            assert_eq!(result, Err(Error::Gone));
            assert_eq!(aux.state(), AuxiliaryState::Isolated);
        } else {
            result.unwrap();
            assert_eq!(aux.state(), AuxiliaryState::Parked);
            s.with_device(|m, _| {
                assert_eq!(m.get(PMA, pma::REFCLK), 0x83);
                assert_eq!(m.get(PMA, pma::TX_POWER0), 0x2a);
                assert_eq!(m.get(PMA, pma::RX_POWER), 0xa);
                assert_eq!(m.get(PMA, pma::LANE_POWER), 0xff);
                assert_eq!(m.get(PMA, pma::ANALOG_POWER), 0xa);
                assert_eq!(m.get(PMA, pma::POWER_TIMER), 0xaa);
                assert_eq!(m.get(PMA, pma::PHY_POWER), 0xa);
                assert_eq!(m.get(UDBG, udbg::CONTROL), 0x20);
            });
            let records = s.records();
            for (start, map) in [(PMA, pma::PMA), (PLL, udbg::AUXILIARY_CLOCK)] {
                let local: Vec<_> = records
                    .iter()
                    .filter_map(|r| {
                        let mut rec = r.record;
                        if let Record::Mmio(io) = &mut rec {
                            if (io.offset == PLL) != (start == PLL) {
                                return None;
                            }
                            io.offset -= start;
                            assert!(hw::regmap::lookup(map, io.offset).is_some());
                        }
                        Some(rec)
                    })
                    .collect();
                assert!(audit::fences(&local, map).next().is_none());
                assert!(audit::sync(&local, map).next().is_none());
            }
        }
        pmu.with_device(|m, _| {
            assert_eq!(m.calls.len(), 2);
            assert_eq!(m.reg(PCIE2_PHY_CONTROL), 0x600);
        });
        close(&s);
        removal.accesses()
    };
    let n = run(u64::MAX);
    assert!(n >= 14);
    println!("auxiliary accesses {n}");
    for k in 0..n {
        run(k);
    }
}

#[test]
fn cancellation_at_every_dwell_and_isolation_failure() {
    for elapsed in [0, 1, 2, 52] {
        let (s, pmu) = fixture();
        let mut ctrl = Syscon::new(pmu.mmio(), Firmware(&pmu), CONFIG);
        let regs = s.mmio();
        let mut aux = Auxiliary::new(regs.window(PMA), regs.window(PLL), CONTROL);
        assert_eq!(
            s.run_within(us(elapsed), aux.park(&s, &mut ctrl, &Timeouts::LINUX)),
            None
        );
        assert_eq!(aux.state(), AuxiliaryState::Stopping);
        pmu.with_device(|m, _| {
            assert_eq!(m.reg(PCIE2_PHY_CONTROL), 0x601);
            m.inject(-2);
        });
        assert!(aux.isolate(&s, &mut ctrl).is_err());
        assert_eq!(aux.state(), AuxiliaryState::Failed);
        aux.isolate(&s, &mut ctrl).unwrap();
        assert_eq!(aux.state(), AuxiliaryState::Isolated);
        s.run(aux.park(&s, &mut ctrl, &Timeouts::LINUX)).unwrap();
        assert_eq!(aux.state(), AuxiliaryState::Parked);
        close(&s);
    }
}

#[test]
fn primary_control_preserves_siblings_and_auxiliary_refusal_is_safe() {
    let (s, pmu) = fixture();
    let mut ctrl = Syscon::new(pmu.mmio(), Firmware(&pmu), CONFIG);
    let port = Pmu(PCIE1_PHY_CONTROL);
    pmu.with_device(|m, _| m.set(PCIE1_PHY_CONTROL, 0x102));
    port.bypass(&mut ctrl, true).unwrap();
    port.calibrated(&mut ctrl, true).unwrap();
    pmu.with_device(|m, _| assert_eq!(m.reg(PCIE1_PHY_CONTROL), 0x503));
    port.bypass(&mut ctrl, false).unwrap();
    port.calibrated(&mut ctrl, false).unwrap();
    pmu.with_device(|m, _| {
        assert_eq!(m.reg(PCIE1_PHY_CONTROL), 0x102);
        m.inject(-1);
    });
    let regs = s.mmio();
    let mut aux = Auxiliary::new(regs.window(PMA), regs.window(PLL), CONTROL);
    assert!(s.run(aux.park(&s, &mut ctrl, &Timeouts::LINUX)).is_err());
    assert_eq!(aux.state(), AuxiliaryState::Isolated);
    pmu.with_device(|m, _| m.vanish());
    assert_eq!(
        s.run(aux.park(&s, &mut ctrl, &Timeouts::LINUX)),
        Err(Error::Gone)
    );
    assert_eq!(aux.state(), AuxiliaryState::Failed);
    assert!(
        !s.records()
            .iter()
            .any(|r| matches!(r.record, Record::Mmio(_)))
    );
    close(&s);
}

#[test]
fn retry_after_pll_gate_does_not_touch_the_pma() {
    let (s, pmu) = fixture();
    let mut ctrl = Syscon::new(pmu.mmio(), Firmware(&pmu), CONFIG);
    let regs = s.mmio();
    let mut aux = Auxiliary::new(regs.window(PMA), regs.window(PLL), CONTROL);
    assert_eq!(
        s.run_within(us(55), aux.park(&s, &mut ctrl, &Timeouts::LINUX)),
        None
    );
    s.clear_trace();
    let now = s.now();
    s.run(aux.park(&s, &mut ctrl, &Timeouts::LINUX)).unwrap();
    assert_eq!(s.now().since(now), us(7));
    assert!(matches!(
        s.trace().as_slice(),
        [sim::Access::Read { offset: PLL, .. }]
    ));
    assert_eq!(aux.state(), AuxiliaryState::Parked);
    close(&s);
}

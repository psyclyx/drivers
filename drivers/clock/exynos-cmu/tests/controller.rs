//! Handoff, serial tables, cancellation and firmware ownership.
mod common;
use common::{CFG, world};
use exynos_cmu::{
    Address, Bank, Clock, Cmu, Controller, Demand, Error, Fault, Invalid, Provider, State,
    Unsupported, Wait,
    id::{
        self, ATCLK, CIS_CLK0, CLKOUT0, CLKOUT1, GATE_DFTMUX_CMU_CIS_CLK0 as CIS_GATE, GATE_MFC,
        MUX_HSI0_USB20_REF as USB, UFS_EMBD, UMUX_CLKCMU_MFC_MFC as MFC,
        VDOUT_CLK_HSI0_USI0_USI as HSI, VDOUT_CLK_PERIC0_USI1_USI as PERI,
    },
    regs::{self, CLKOUT, QCH_CON},
};
use exynos_cmu_model::{Injection, banks};
use exynos_pmu::{Controller as Pmu, Gate};
use exynos_pmu_model::{Firmware, PmuModel};
use hw::{NopHal, Reg, testing::ZeroMmio, time::us};
use sim::{DMA_BASE, Sim};

#[test]
fn identities() {
    assert_eq!(id::ALL.len(), 174);
    let mut count = 0;
    for &id in id::ALL {
        assert_eq!(Clock::named(id.name()), Some(id));
        let n = id.binding();
        match Clock::from_binding(n) {
            Ok(one) => assert_eq!(id, one),
            Err(Error::Invalid(Invalid::Alias(a))) => {
                assert_eq!(a, n);
                let mut group = Clock::candidates(n);
                assert_eq!(Clock::candidates(n).count(), 2);
                assert!(group.any(|c| c == id));
                count += 1;
            }
            _ => panic!("{} missing", id.name()),
        }
        if let Some(a) = id.address() {
            assert!(a.reg.offset + 4 <= a.unit.bytes());
        }
    }
    assert_eq!(count, 24);
    assert_eq!(
        Clock::from_binding(13),
        Err(Error::Invalid(Invalid::Clock(13)))
    );
    assert_eq!(
        id::GATE_PCIE_GEN3A_1_AXI.address().unwrap().reg.offset,
        0x3060
    );
    assert_eq!(
        id::GATE_PCIE_GEN3B_1_AXI.address().unwrap().reg.offset,
        0x305c
    );
}
#[test]
fn every_gate() {
    let h = world();
    let windows: Vec<_> = Cmu::ALL
        .iter()
        .map(|&u| banks(&h, [u]).into_iter().next().unwrap())
        .collect();
    let mut c = Controller::new(&windows, CFG).unwrap();
    let mut pads = syscon::Direct::new(hw::ArrayMmio::<4096>::new(), 0x4000);
    c.start(&h).unwrap();
    for &id in id::ALL {
        h.run(c.request(&mut pads, &h, id, Demand::Gate)).unwrap();
        assert!(c.requested(id));
        if let Err(e) = c.rate(id) {
            assert_eq!(e, Error::Unsupported(Unsupported::Rate));
            assert!(c.channel(id).is_ok() && id.parent().is_none());
        }
    }
    for &id in id::ALL {
        h.run(c.request(&mut pads, &h, id, Demand::Off)).unwrap();
    }
    c.stop(&h).unwrap();
}
#[test]
fn serial_tables() {
    let h = world();
    let windows = banks(&h, [Cmu::Top, Cmu::Peric0, Cmu::Peric1, Cmu::Hsi0]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    c.start(&h).unwrap();
    let mut rows = 0;
    for &id in id::ALL {
        for step in id.steps() {
            let hz = u64::from(step.nominal);
            let target = if hz <= 24_000_000 {
                24_576_000 / u64::from(step.ratio)
            } else {
                hz
            };
            assert_eq!(c.round_rate(id, hz), Ok(target), "{}", id.name());
            assert_eq!(h.run(c.set_rate(&h, id, hz)), Ok(target));
            assert_eq!(c.rate(id), Ok(target));
            if let Some(parent) = step.parent {
                assert_eq!(c.parent_index(id), Ok(parent));
            }
            rows += 1;
        }
    }
    assert_eq!(rows, 177);
    h.run(c.request(&mut (), &h, PERI, Demand::Rate(24_576_000)))
        .unwrap();
    assert_eq!(c.rate(PERI), Ok(24_576_000));
    h.run(c.request(&mut (), &h, PERI, Demand::Rate(24_576_001)))
        .unwrap();
    assert_eq!(c.rate(PERI), Ok(40_000_000));
    assert_eq!(
        h.run(c.set_rate(&h, HSI, 3_999_999)),
        Err(Error::Unsupported(Unsupported::Rate))
    );
    assert_eq!(h.run(c.set_rate(&h, HSI, 90_000_000)), Ok(80_000_000));
}
#[test]
fn new_source_before_faster_divisor() {
    let h = world();
    let windows = banks(&h, [Cmu::Top, Cmu::Peric0]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    c.start(&h).unwrap();
    h.with_device(|d, _| d.writes.clear());
    h.run(c.set_rate(&h, PERI, 100_000_000)).unwrap();
    h.run(c.set_rate(&h, PERI, 24_000_000)).unwrap();
    h.with_device(|d, _| {
        let base = d.config().base(Cmu::Peric0);
        assert_eq!(
            d.writes,
            [
                (base + 0x1810, 3),
                (base + 0x650, 16),
                (base + 0x650, 0),
                (base + 0x1810, 0)
            ]
        );
    });
}
#[test]
fn interrupted_pair() {
    let h = world();
    let windows = banks(&h, [Cmu::Top, Cmu::Peric0]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    c.start(&h).unwrap();
    let ask = Demand::Rate(100_000_000);
    assert!(
        h.run_within(us(3), c.request(&mut (), &h, PERI, ask))
            .is_none()
    );
    assert_eq!(c.state(), State::Changing);
    assert!(!c.requested(PERI));
    assert_eq!(c.stop(&h), Err(Error::Invalid(Invalid::State)));
    h.run(c.recover(&mut (), &h)).unwrap();
    assert_eq!(c.rate(PERI), Ok(24_576_000));
    let mux = Address {
        unit: Cmu::Peric0,
        reg: Reg::new(0x650),
    };
    h.with_device(|d, _| d.inject(Injection::Stall(mux)));
    let r = h.run(c.request(&mut (), &h, PERI, ask));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Update,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(h.run(c.recover(&mut (), &h)).is_err());
    h.with_device(|d, _| d.release());
    h.run(c.recover(&mut (), &h)).unwrap();
    assert_eq!(c.rate(PERI), Ok(24_576_000));
    h.run(c.request(&mut (), &h, PERI, ask)).unwrap();
    assert_eq!(c.rate(PERI), Ok(100_000_000));
}
#[test]
fn nested_gate() {
    let h = world();
    let windows = banks(&h, [Cmu::Top, Cmu::Mfc]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    c.start(&h).unwrap();
    for id in [GATE_MFC, MFC] {
        h.run(c.request(&mut (), &h, id, Demand::Gate)).unwrap();
        assert_eq!(c.rate(id), Ok(711_000_000));
    }
    h.run(c.request(&mut (), &h, MFC, Demand::Off)).unwrap();
    assert_eq!(c.parent_index(MFC), Ok(1));
    assert_eq!(
        h.run(c.set_parent(&h, MFC, 0)),
        Err(Error::Invalid(Invalid::Active))
    );
    h.run(c.request(&mut (), &h, GATE_MFC, Demand::Off))
        .unwrap();
    assert_eq!(c.parent_index(MFC), Ok(0));
}

#[test]
fn shared_trace_clock() {
    use clock::Manager;
    use regs::{ATCLK_REQ, QACTIVE};
    const OTHER: u32 = 0x5a5b_2002;
    let h = world();
    let windows = banks(&h, [Cmu::Misc, Cmu::EtrSfr]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    let mut clients = Manager::<_, 4>::new();
    h.with_device(|d, _| d.set(Cmu::EtrSfr, QACTIVE, OTHER));
    let read = || h.with_device(|d, _| d.word(Cmu::EtrSfr, QACTIVE));
    c.start(&h).unwrap();
    assert_eq!(Clock::from_binding(1258), Ok(ATCLK));
    assert_eq!(ATCLK.parent(), Some(id::DOUT_CLK_MISC_NOCP));
    let hz = u64::from(CFG.oscillator);
    assert_eq!(c.rate(ATCLK), Ok(hz));
    assert_eq!(
        h.run(c.request(&mut (), &h, ATCLK, Demand::Rate(hz + 1))),
        Err(Unsupported::Rate.into())
    );
    assert_eq!(read(), OTHER);
    // Two links and two sinks share the same physical request. A minimum
    // rate vote must turn the gate on even with a fixed parent rate.
    for n in 0..4 {
        let demand = if n == 0 {
            Demand::Rate(hz)
        } else {
            Demand::Gate
        };
        h.run(clients.port(&mut c, n).request(&mut (), &h, ATCLK, demand))
            .unwrap();
        assert_eq!(read(), OTHER | ATCLK_REQ);
    }
    assert_eq!(
        h.run(c.set_rate(&h, id::DOUT_CLK_MISC_NOCP, hz / 2)),
        Err(Invalid::Active.into())
    );
    assert_eq!(c.stop(&h), Err(Invalid::Active.into()));
    for n in 0..4 {
        h.run(
            clients
                .port(&mut c, n)
                .request(&mut (), &h, ATCLK, Demand::Off),
        )
        .unwrap();
        assert_eq!(read(), OTHER | u32::from(n != 3));
    }
    h.with_device(|dev, _| assert_eq!(dev.writes.len(), 2));
    c.stop(&h).unwrap();
}
#[test]
fn trace_readback() {
    let h = world();
    let windows = banks(&h, [Cmu::EtrSfr]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    c.start(&h).unwrap();
    let gate = ATCLK.address().unwrap();
    h.with_device(|d, _| d.inject(Injection::Ignore(gate)));
    assert_eq!(
        h.run(c.request(&mut (), &h, ATCLK, Demand::Gate)),
        Err(Fault::Verify.into())
    );
    assert!(!c.requested(ATCLK));
    h.with_device(|d, _| d.release());
    h.run(c.recover(&mut (), &h)).unwrap();
    h.run(c.request(&mut (), &h, ATCLK, Demand::Gate)).unwrap();
    assert_eq!(c.rate(ATCLK), Err(Unsupported::Unit(Cmu::Misc).into()));
    h.run(c.request(&mut (), &h, ATCLK, Demand::Off)).unwrap();
    c.stop(&h).unwrap();
}
#[test]
fn camera_handoff() {
    let h = world();
    let gate = QCH_CON.at(1, 4);
    let initial = 0x8021;
    h.with_device(|d, _| {
        d.set(Cmu::Top, gate, initial);
        d.inject(Injection::Ignore(CIS_GATE.address().unwrap()));
    });
    let windows = banks(&h, [Cmu::Top]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    assert_eq!(c.start(&h), Err(Error::Device(Fault::Verify)));
    h.with_device(|d, _| d.release());
    c.start(&h).unwrap();
    let before = c.channel(CIS_GATE).unwrap();
    assert!(!before.automatic && before.ignore_force && !before.requested);
    h.run(c.set_parent(&h, CIS_CLK0, 3)).unwrap();
    assert_eq!(c.rate(CIS_CLK0), Ok(400_000_000));
    h.run(c.request(&mut (), &h, CIS_CLK0, Demand::Rate(24_000_000)))
        .unwrap();
    assert_eq!(c.rate(CIS_CLK0), Ok(25_000_000));
    h.run(c.request(&mut (), &h, CIS_GATE, Demand::Gate))
        .unwrap();
    assert!(c.channel(CIS_GATE).unwrap().requested);
    assert_eq!(c.stop(&h), Err(Error::Invalid(Invalid::Active)));
    for id in [CIS_GATE, CIS_CLK0] {
        h.run(c.request(&mut (), &h, id, Demand::Off)).unwrap();
    }
    c.stop(&h).unwrap();
    h.with_device(|d, _| assert_eq!(d.word(Cmu::Top, gate), initial));
}
#[test]
fn live_rates() {
    let h = world();
    let windows = banks(&h, [Cmu::Top, Cmu::Hsi0]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    c.start(&h).unwrap();
    h.run(c.set_parent(&h, UFS_EMBD, 2)).unwrap();
    assert_eq!(
        h.run(c.set_rate(&h, UFS_EMBD, 105_000_000)),
        Ok(100_000_000)
    );
    assert_eq!(
        h.run(c.set_parent(&h, UFS_EMBD, 4)),
        Err(Error::Invalid(Invalid::Parent))
    );
    h.with_device(|d, _| {
        d.set(
            Cmu::Hsi0,
            regs::PLL_CON3,
            0x8000_0000 | 125 << 16 | 2 << 8 | 1,
        );
        d.set(Cmu::Hsi0, Reg::new(0x1804), 3);
        d.set(Cmu::Hsi0, Reg::new(0x0630), 16);
    });
    assert_eq!(c.rate(USB), Ok(192_000_000));
    assert_eq!(h.run(c.set_rate(&h, USB, 25_000_000)), Ok(26_000_000));
    assert_eq!(c.parent_index(USB), Ok(1));
    h.run(c.set_parent(&h, USB, 0)).unwrap();
    h.with_device(|d, _| d.set(Cmu::Hsi0, regs::PLL_CON3, 0x8000_0000));
    assert_eq!(c.rate(USB), Err(Error::Device(Fault::Pll)));
    h.with_device(|d, _| d.vanish());
    assert_eq!(c.rate(USB), Err(Error::Gone));
}
#[test]
fn pad_waits_for_verified_selection() {
    let h = world();
    let s = Sim::new(PmuModel::default(), DMA_BASE);
    let mut p = Pmu::new(s.mmio(), Firmware(&s), exynos_pmu_model::CONFIG);
    let mut c = Controller::<ZeroMmio>::new(&[], CFG).unwrap();
    c.start(&h).unwrap();
    p.acquire(Gate::Nfc).unwrap();
    let pad = CLKOUT.at(1, 4);
    // Each selector bit is a separate protected operation. Lose each
    // change, including the disable of a live pad and the final enable.
    for (inherited, calls) in [(0x1_3f01, 7), (0x1_3f00, 8)] {
        for skip in 0..calls {
            for reply in [0, -4] {
                s.with_device(|d, _| {
                    d.set(pad, inherited);
                    d.inject_after(skip, reply);
                });
                let fault = if reply == 0 {
                    Fault::Verify
                } else {
                    Fault::System(hw::Kind::Device)
                };
                assert_eq!(
                    h.run(c.request(&mut p, &h, CLKOUT1, Demand::Gate)),
                    Err(Error::Device(fault))
                );
                assert!(!c.requested(CLKOUT1));
                s.with_device(|d, _| {
                    let observed = d.reg(pad);
                    if inherited & regs::CLKOUT_DISABLE == 0 && skip == 0 {
                        assert_eq!(observed, inherited);
                    } else {
                        assert_ne!(observed & regs::CLKOUT_DISABLE, 0);
                    }
                });
                h.run(c.recover(&mut p, &h)).unwrap();
                s.with_device(|d, _| assert_eq!(d.reg(pad), inherited));
            }
        }
        h.run(c.request(&mut p, &h, CLKOUT1, Demand::Gate)).unwrap();
        s.with_device(|d, _| assert_eq!(d.reg(pad), 0x1_0000));
        h.run(c.request(&mut p, &h, CLKOUT1, Demand::Off)).unwrap();
    }
    // A failed restoration must also leave the pad disabled. A second
    // recovery reselects the original source before exposing it.
    for skip in 0..7 {
        s.with_device(|d, _| {
            d.set(pad, 0x1_3f00);
            d.inject_after(7, -4);
        });
        assert!(h.run(c.request(&mut p, &h, CLKOUT1, Demand::Gate)).is_err());
        s.with_device(|d, _| d.inject_after(skip, 0));
        assert_eq!(
            h.run(c.recover(&mut p, &h)),
            Err(Error::Device(Fault::Verify))
        );
        s.with_device(|d, _| assert_ne!(d.reg(pad) & regs::CLKOUT_DISABLE, 0));
        h.run(c.recover(&mut p, &h)).unwrap();
        s.with_device(|d, _| assert_eq!(d.reg(pad), 0x1_3f00));
    }
    p.release(Gate::Nfc).unwrap();
    c.stop(&h).unwrap();
}
#[test]
fn pad_and_pmu() {
    let h = world();
    let s = Sim::new(PmuModel::default(), DMA_BASE);
    let mut p = Pmu::new(s.mmio(), Firmware(&s), exynos_pmu_model::CONFIG);
    let mut c = Controller::<ZeroMmio>::new(&[], CFG).unwrap();
    c.start(&h).unwrap();
    p.acquire(Gate::Nfc).unwrap();
    let pad = CLKOUT.at(1, 4);
    s.with_device(|d, _| {
        d.set(pad, d.reg(pad) | 0x3f01);
        d.inject(-4);
    });
    let failed = h.run(c.request(&mut p, &h, CLKOUT1, Demand::Gate));
    assert_eq!(failed, Err(Error::Device(Fault::System(hw::Kind::Device))));
    h.run(c.recover(&mut p, &h)).unwrap();
    s.with_device(|d, _| assert_eq!(d.reg(pad), 0x1_3f01));
    h.run(c.request(&mut p, &h, CLKOUT1, Demand::Gate)).unwrap();
    assert!(p.enabled(Gate::Nfc).unwrap());
    s.with_device(|d, _| assert_eq!(d.reg(pad), 0x1_0000));
    h.run(c.request(&mut p, &h, CLKOUT1, Demand::Off)).unwrap();
    s.with_device(|d, _| assert_eq!(d.reg(pad), 0x1_0001));
    p.release(Gate::Nfc).unwrap();
    assert_eq!(
        h.run(c.request(&mut (), &h, CLKOUT0, Demand::Gate)),
        Err(Error::Unsupported(Unsupported::Pad))
    );
    c.stop(&h).unwrap();
}
#[test]
fn invalid() {
    let h = world();
    assert!(Bank::new(Cmu::Top, h.mmio(), Cmu::Top.bytes() - 1).is_err());
    let wrong = banks(&h, [Cmu::Top, Cmu::Top]);
    assert!(Controller::new(&wrong, CFG).is_err());
    let windows = banks(&h, [Cmu::Peric0]);
    let mut c = Controller::new(&windows, CFG).unwrap();
    c.start(&h).unwrap();
    assert_eq!(
        c.rate(CIS_CLK0),
        Err(Error::Unsupported(Unsupported::Unit(Cmu::Top)))
    );
    assert_eq!(
        h.run(c.request(&mut (), &h, PERI, Demand::Rate(0))),
        Err(Error::Invalid(Invalid::Rate))
    );
    h.run(c.request(&mut (), &h, PERI, Demand::Rate(12_000_000)))
        .unwrap();
    assert_eq!(c.rate(PERI), Ok(12_288_000));
}
#[test]
fn send() {
    let h = NopHal::new();
    let windows = [Bank::new(Cmu::Top, ZeroMmio, 0x4000).unwrap()];
    let mut c = Controller::new(
        &windows,
        exynos_cmu::Config {
            ignore_force: false,
            ..CFG
        },
    )
    .unwrap();
    c.start(&h).unwrap();
    let mut bus = ();
    {
        let f = c.request(&mut bus, &h, CIS_GATE, Demand::Gate);
        hw::testing::assert_send(&f);
        println!("request {}", size_of_val(&f));
    }
    {
        let f = c.set_rate(&h, UFS_EMBD, 100_000_000);
        hw::testing::assert_send(&f);
        println!("set_rate {}", size_of_val(&f));
    }
    {
        let f = c.recover(&mut bus, &h);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
}

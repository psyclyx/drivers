//! Real GCC rates feed card identification, DLL programming and the
//! two traffic votes. The bus levels are synthetic caller policies.
#[path = "common/msm.rs"]
mod common;

use clock::Demand;
use common::{S, card_model, emmc, round_trip, socket};
use core::{cell::Cell, time::Duration};
use hw::time::ms;
use interconnect::{Bandwidth, Path as _, Table};
use qcom_cc::{
    Block, Config, Controller as Clocks, Inputs,
    gcc::{
        GCC_SDCC1_AHB_CLK, GCC_SDCC1_APPS_CLK, GCC_SDCC2_AHB_CLK, GCC_SDCC2_APPS_CLK,
        reset::{GCC_SDCC1_BCR, GCC_SDCC2_BCR},
    },
};
use qcom_cc_model::{Model as Gcc, Supplies};
use qcom_icc::{
    Binding, Config as Policy, Controller as Fabric, Path, Ports,
    holi::{MASTER_AMPSS_M0, MASTER_EMMC, MASTER_SDCC_2, SLAVE_EBI, SLAVE_EMMC_CFG, SLAVE_SDCC_2},
};
use qcom_icc_model::{Clocks as BusClocks, Model as Noc, Service};
use sdhci::{
    Controller, Timing,
    card::{mmc, sd},
    msm::{Action, Resources, bandwidth, byte_rate},
};
use sdhci_model::{CardConfig, MsmModel};
use sim::{DMA_BASE, Sim, SimMmio};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Interrupt {
    Withdraw,
    Release,
    Repair,
    Rate,
}

struct Platform<'a, F> {
    interrupt: &'a Cell<Option<Interrupt>>,
    active: Option<u32>,
    host: &'a S,
    observe: F,
    gcc: &'a mut Clocks<SimMmio<Gcc>>,
    power: &'a mut Supplies,
    apps: u16,
    reset: u16,
    fabric: Ports<'a, SimMmio<Noc>, SimMmio<Noc>, BusClocks, 2, 2>,
    rpm: &'a mut Service,
    table: Table<'a, u32, 2>,
}
impl<F: FnMut(Action) -> sdhci::Result<u32>> Resources for Platform<'_, F> {
    fn needs_clock_recovery(&self, _action: Action) -> bool {
        self.fabric.pending().is_some() || self.gcc.state() != qcom_cc::State::Running
    }
    async fn recover_clock(&mut self, action: Action) -> sdhci::Result<()> {
        if self.interrupt.get() == Some(Interrupt::Repair) {
            self.interrupt.set(None);
            hw::wait::delay(self.host, ms(100)).await;
        }
        if self.fabric.pending().is_some() {
            self.fabric
                .restore(self.rpm, self.host)
                .await
                .map_err(|_| sdhci::Fault::Resource)?;
        }
        self.power.delay = Duration::ZERO;
        if self.gcc.state() != qcom_cc::State::Running {
            self.gcc
                .restore(self.power, self.host)
                .await
                .map_err(|_| sdhci::Fault::Resource)?;
        }
        // Disabling APPS precedes releasing bandwidth. Restore the
        // previous demand if only the clock change committed.
        if action == Action::Bandwidth(0)
            && let Some(hz) = self.active
        {
            self.gcc
                .set(self.power, self.host, self.apps, Demand::Rate(hz.into()))
                .await
                .unwrap();
        }
        Ok(())
    }
    async fn apply(&mut self, action: Action) -> sdhci::Result<u32> {
        match action {
            Action::CoreReset(on) => self.gcc.reset(self.reset, on).unwrap(),
            Action::Rate(max) => {
                let hz = Block::Gcc.table_floor(self.apps, max).unwrap();
                if self.interrupt.get() == Some(Interrupt::Rate) {
                    self.interrupt.set(None);
                    self.power.delay = ms(100);
                }
                self.gcc
                    .set(self.power, self.host, self.apps, Demand::Rate(hz.into()))
                    .await
                    .unwrap();
                self.active = Some(hz);
                let delivered = self.gcc.rate(self.apps).unwrap();
                assert!(delivered <= max);
                return (self.observe)(Action::Rate(delivered));
            }
            Action::Bandwidth(bytes) => {
                let vector = bandwidth(self.table, bytes);
                if bytes == 0 {
                    self.gcc
                        .set(self.power, self.host, self.apps, Demand::Off)
                        .await
                        .unwrap();
                    if self.interrupt.get() == Some(Interrupt::Release) {
                        self.interrupt.set(None);
                        hw::wait::delay(self.host, ms(100)).await;
                    }
                    if self.interrupt.get() == Some(Interrupt::Withdraw) {
                        self.interrupt.set(None);
                        self.rpm.backend.fail =
                            Some((self.rpm.backend.sent.len() + 1, hw::Kind::Timeout));
                    }
                }
                self.fabric
                    .request(self.rpm, self.host, vector)
                    .await
                    .map_err(|_| sdhci::Fault::Resource)?;
                if bytes == 0 {
                    self.active = None;
                }
                assert_eq!(self.fabric.pending(), None);
                let applied = self
                    .fabric
                    .committed()
                    .map(|x| x.map_or(Bandwidth::ZERO, |v| v.bandwidth));
                assert_eq!(applied, vector);
            }
            _ => {}
        }
        (self.observe)(action)
    }
}

fn vote(a: u32) -> [Bandwidth; 2] {
    [Bandwidth::kbps(100 * a, 200 * a), Bandwidth::kbps(a, 4 * a)]
}

fn exercise(fixed: bool) {
    let (cfg, card, ahb, apps, reset, master, slave) = if fixed {
        (
            emmc(),
            CardConfig::hs400(512, true),
            GCC_SDCC1_AHB_CLK,
            GCC_SDCC1_APPS_CLK,
            GCC_SDCC1_BCR,
            MASTER_EMMC,
            SLAVE_EMMC_CFG,
        )
    } else {
        (
            socket(),
            CardConfig::uhs(2048),
            GCC_SDCC2_AHB_CLK,
            GCC_SDCC2_APPS_CLK,
            GCC_SDCC2_BCR,
            MASTER_SDCC_2,
            SLAVE_SDCC_2,
        )
    };
    let s = S::new(MsmModel::new(card_model(card)), DMA_BASE);
    let clk = Sim::new(Gcc::new(Block::Gcc), DMA_BASE);
    let mut gcc = Clocks::new(clk.mmio(), Config::new(Block::Gcc, Inputs::default()));
    let mut rails = Supplies::default();
    s.run(gcc.start(&mut rails, &s)).unwrap();
    s.run(gcc.set(&mut rails, &s, ahb, Demand::Gate)).unwrap();
    s.run(gcc.set(&mut rails, &s, apps, Demand::Rate(400_000)))
        .unwrap();
    s.run(gcc.sync(&mut rails, &s)).unwrap();

    let mem = Sim::new(Noc::default(), DMA_BASE);
    let system = Sim::new(Noc::default(), DMA_BASE);
    let mut icc = Fabric::<_, _, 2>::new(mem.mmio(), system.mmio(), Policy::HOLI).unwrap();
    let mut rpm = Service::default();
    let mut clocks = BusClocks::default();
    s.run(icc.start(&mut rpm, &mut clocks, &s)).unwrap();
    s.run(icc.sync(&mut rpm, &mut clocks, &s)).unwrap();
    let bindings = [
        Binding {
            client: 0,
            path: Path::new(master, SLAVE_EBI).unwrap(),
            active_only: false,
        },
        Binding {
            client: 1,
            path: Path::new(MASTER_AMPSS_M0, slave).unwrap(),
            active_only: true,
        },
    ];
    let rows = [
        (500_000, vote(5)),
        (64_000_000, vote(640)),
        (128_000_000, vote(1280)),
        (400_000_000, vote(4000)),
    ];
    let interrupt = Cell::new(None);
    let platform = Platform {
        interrupt: &interrupt,
        active: Some(400_000),
        host: &s,
        observe: MsmModel::provider(&s),
        apps,
        reset,
        gcc: &mut gcc,
        power: &mut rails,
        fabric: icc.ports(&mut clocks, bindings).unwrap(),
        rpm: &mut rpm,
        table: Table::new(&rows).unwrap(),
    };
    let mut host = Controller::new_msm(s.mmio(), Some(s.alloc(4096, 4096)), platform, cfg).unwrap();
    host.set_card_status(true, false);
    s.run(host.add_host(&s)).unwrap();
    s.run(host.reset_core(&s)).unwrap();
    let mut scratch = s.alloc(512, 512);
    let card = if fixed {
        s.run(mmc::attach(&mut host, &s, &mut scratch)).unwrap()
    } else {
        s.run(sd::attach(&mut host, &s, &mut scratch)).unwrap()
    };
    let src = host.platform().core_hz();
    let expected = if fixed {
        assert_eq!(card.timing, Timing::MmcHs400);
        assert!(card.enhanced_strobe && host.platform().calibrated());
        assert_eq!(src, 384_000_000);
        assert_eq!(host.actual_clock(), src / 2);
        vote(4000)
    } else {
        assert_eq!(card.timing, Timing::UhsSdr104);
        assert!(src.abs_diff(202_000_000) <= 500);
        assert_eq!(host.actual_clock(), src);
        vote(1280)
    };
    assert_eq!(
        s.with_device(|m, _| m.bandwidth()),
        byte_rate(src, card.bus_width)
    );
    let committed = host.platform().resources().fabric.committed();
    assert_eq!(committed.map(|req| req.unwrap().bandwidth), expected);
    round_trip(&s, &mut host, &card);
    // Lose a NoC acknowledgement after the APPS vote was dropped.
    interrupt.set(Some(Interrupt::Withdraw));
    assert_eq!(s.run(host.gate_bus(&s)), Err(sdhci::Fault::Resource.into()));
    assert!(host.platform().clock_pending());
    let p = host.platform().resources();
    assert_eq!(p.gcc.enabled(apps), Ok(false));
    assert_eq!(p.gcc.enabled(ahb), Ok(true));
    assert_eq!(p.fabric.pending(), Some(&[Bandwidth::ZERO; 2]));
    assert_eq!(p.fabric.committed(), committed);
    interrupt.set(Some(Interrupt::Repair));
    assert_eq!(s.run_within(ms(10), host.recover_clock(&s)), None);
    assert!(host.platform().clock_pending());
    s.run(host.recover_clock(&s)).unwrap();
    assert!(!host.platform().clock_pending());
    assert!(!host.platform().clock_ready());
    let p = host.platform().resources();
    assert_eq!(p.fabric.committed(), committed);
    assert_eq!(p.gcc.enabled(apps), Ok(true));
    assert_eq!(p.gcc.rate(apps), Ok(src));

    s.run(host.gate_bus(&s)).unwrap();
    assert_eq!(host.platform().resources().fabric.committed(), [None; 2]);
    assert_eq!(host.platform().resources().gcc.enabled(apps), Ok(false));
    // Cancel midway through the GCC voltage ramp on wake.
    interrupt.set(Some(Interrupt::Rate));
    assert_eq!(s.run_within(ms(10), host.resume_bus(&s)), None);
    assert!(host.platform().clock_pending());
    assert_eq!(
        host.platform().resources().gcc.state(),
        qcom_cc::State::Changing
    );
    s.run(host.resume_bus(&s)).unwrap();
    assert!(host.platform().clock_ready());
    assert_eq!(host.platform().resources().gcc.enabled(apps), Ok(true));
    assert_eq!(host.platform().resources().fabric.committed(), committed);
    round_trip(&s, &mut host, &card);
    // Dropping the release future leaves the host, mappings and votes
    // owned until the previous demand has been reconciled.
    interrupt.set(Some(Interrupt::Release));
    assert_eq!(s.run_within(ms(10), host.remove_host(&s)), None);
    assert!(host.platform().clock_pending());
    assert_eq!(host.platform().resources().gcc.enabled(apps), Ok(false));
    assert_eq!(host.platform().resources().fabric.committed(), committed);
    assert_eq!(
        s.run(host.remove_host(&s)),
        Err(sdhci::Invalid::ClockPending.into())
    );
    s.run(host.recover_clock(&s)).unwrap();
    assert!(!host.platform().clock_ready());
    assert_eq!(host.platform().resources().gcc.enabled(apps), Ok(true));
    s.run(host.remove_host(&s)).unwrap();
    assert_eq!(icc.clients(), &[None; 2]);
    assert_eq!(gcc.enabled(apps), Ok(false));
    assert_eq!(gcc.enabled(ahb), Ok(true));
    s.run(icc.stop(&mut rpm, &mut clocks, &s)).unwrap();
    s.run(gcc.stop(&mut rails, &s)).unwrap();
    assert_eq!(rails.levels, [0; 2]);
}

#[test]
fn emmc_hs400_es_with_rounded_source() {
    exercise(true);
}
#[test]
fn sd_uhs_with_rounded_source() {
    exercise(false);
}

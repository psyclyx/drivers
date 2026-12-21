//! GCC, NoC, TLMM and RPM regulators around a live UFS host. Synthetic
//! vectors and independent simulators represent the caller's policy.
mod common;
#[path = "common/rails.rs"]
mod rails;

use clock::Demand;
use common::{QSim, make_dev, make_list, make_tasks, qcom_cfg};
use interconnect::{Bandwidth, Path as _, Table};
use qcom_cc::{
    Block, Config, Controller as Clocks, Edit, Inputs,
    gcc::{
        GCC_SYS_NOC_UFS_PHY_AXI_CLK as FABRIC, GCC_UFS_MEM_CLKREF_CLK as REF,
        GCC_UFS_PHY_AHB_CLK as AHB, GCC_UFS_PHY_AXI_CLK as CORE, GCC_UFS_PHY_PHY_AUX_CLK as AUX,
        GCC_UFS_PHY_RX_SYMBOL_0_CLK as RX, GCC_UFS_PHY_TX_SYMBOL_0_CLK as TX,
        GCC_UFS_PHY_UNIPRO_CORE_CLK as UNIPRO, reset::GCC_UFS_PHY_BCR,
    },
};
use qcom_cc_model::{Model as Gcc, Supplies};
use qcom_icc::{
    Binding, Config as Policy, Controller as Fabric, Path, Ports,
    holi::{MASTER_AMPSS_M0, MASTER_UFS_MEM, SLAVE_EBI, SLAVE_UFS_MEM_CFG},
};
use qcom_icc_model::{Clocks as BusClocks, Model as Noc, Service};
use qcom_rpm_regulator::{
    Controller as Regulator, Key, Scope,
    demand::{Bank, Slot},
};
use qcom_tlmm::{Controller as Pins, regs::UFS_RESET_IO};
use qcom_tlmm_model::TlmmModel;
use rails::{PROFILE, Rig, config, rails};
use regulator::{Level, demand::Switch};
use rpm::{Set, Value};
use sim::{DMA_BASE, Sim, SimMmio};
use ufs::{
    Controller, Error, Invalid,
    platform::Series,
    qcom::{Action, Gate, Rates, Reset, Resources, RuntimePhy, Speed, bandwidth},
    wire::uic::PaLayerAttr,
};
use ufs::{
    pm::{Ports as PowerPorts, Session, Target},
    supplies::State,
    wire::power::Currents,
};
use ufs_model::qcom::{ModelConfig, PHY, QcomModel};

const HIGH: Rates = Rates {
    core: 200_000_000,
    unipro: 150_000_000,
};
const LOW: Rates = Rates {
    core: 50_000_000,
    unipro: 37_500_000,
};
const ACTIVE: Speed = Speed::Hs {
    series: Series::B,
    gear: 3,
    lanes: 1,
};

fn vote(x: u32) -> [Bandwidth; 2] {
    [Bandwidth::kbps(10 * x, 100 * x), Bandwidth::kbps(x, 2 * x)]
}

fn clocks(r: Rates) -> [Edit; 2] {
    [(CORE, r.core), (UNIPRO, r.unipro)].map(|(id, hz)| Edit {
        id,
        demand: Demand::Rate(hz.into()),
    })
}

struct Phy {
    regs: [Regulator<2>; 2],
    votes: [Switch<Slot>; 3],
}

impl Phy {
    fn new(s: &QSim, rpm: &mut rpm_model::Model) -> Self {
        let mut regs = [4, 5].map(|id| Regulator::new(config(id)));
        for c in &mut regs {
            s.run(c.start(rpm, s)).unwrap();
        }
        // The PLL and pad use distinct consumers on the same LDO.
        let slots = Bank::new(&mut rails(&mut regs), rpm)
            .unwrap()
            .consumers([
                (0, 0, Scope::Both),
                (1, 0, Scope::Both),
                (1, 1, Scope::Both),
            ])
            .unwrap();
        let votes = Switch::array(
            slots,
            [
                Gate::Analog.supply(35_000).unwrap(),
                Gate::Pll.supply(9_000).unwrap(),
                Gate::Pad.supply(4_000).unwrap(),
            ],
        )
        .unwrap();
        Self { regs, votes }
    }

    async fn gate(&mut self, s: &QSim, rpm: &mut rpm_model::Model, g: Gate, on: bool) {
        let i = match g {
            Gate::Analog => 0,
            Gate::Pll => 1,
            Gate::Pad => 2,
            _ => {
                assert_eq!(g.supply(0), None);
                return;
            }
        };
        let mut ports = rails(&mut self.regs);
        let mut bank = Bank::new(&mut ports, rpm).unwrap();
        self.votes[i]
            .level(&mut bank, s, u16::from(on))
            .await
            .unwrap();
        let value = |id, key: Key| rpm.get(Set::Active, config(id).resource, key.code());
        if i == 0 {
            assert_eq!(value(4, Key::Voltage), on.then_some(Value::Word(800_000)));
        } else {
            // A host pad may keep the shared LDO in low-power mode
            // while the PLL withdraws its independent vote.
            let active = [0, 1].map(|slot| self.regs[1].client(slot).unwrap().is_some());
            assert_eq!(active[i - 1], on);
            let mode = match active {
                [false, false] => None,
                [true, true] => Some(7),
                _ => Some(4),
            };
            assert_eq!(value(5, Key::LdoMode), mode.map(Value::Word));
            assert_eq!(value(5, Key::Voltage), mode.map(|_| Value::Word(1_200_000)));
        }
    }
}

struct Platform<'a, F> {
    phy: Phy,
    pins: Pins<SimMmio<TlmmModel>>,
    host: &'a QSim,
    observe: F,
    gcc: &'a mut Clocks<SimMmio<Gcc>>,
    power: &'a mut Supplies,
    fabric: Ports<'a, SimMmio<Noc>, SimMmio<Noc>, BusClocks, 2, 2>,
    rpm: &'a mut Service,
    table: Table<'a, Speed, 2>,
    replayed: bool,
    interrupted: bool,
    slow_rate: bool,
    repairs: usize,
}

impl<F: FnMut(Action) -> ufs::Result<()>> Resources<Action> for Platform<'_, F> {
    async fn recover(&mut self, action: Action) -> ufs::Result<()> {
        self.repairs += 1;
        if matches!(action, Action::Rates(_)) {
            self.power.delay = core::time::Duration::ZERO;
        }
        if self.gcc.state() != qcom_cc::State::Running {
            self.gcc
                .restore(self.power, self.host)
                .await
                .map_err(|_| ufs::Fault::Resource)?;
        }
        match action {
            Action::Gate(Gate::Analog, true) if self.repairs == 1 => {
                // Lose an acknowledgement during the first repair.
                let rpm = &mut self.rpm.backend;
                rpm.fail = Some((rpm.sent.len(), hw::Kind::Timeout));
            }
            Action::Gate(Gate::Tx(0), false) => {
                // GCC committed this change before our injected delay.
                assert_eq!(self.gcc.enabled(TX), Ok(false));
                self.gcc
                    .set(self.power, self.host, TX, Demand::Gate)
                    .await
                    .unwrap();
            }
            Action::Bandwidth(_) => self.fabric.restore(self.rpm, self.host).await.unwrap(),
            _ => {}
        }
        for c in &mut self.phy.regs {
            if c.state() != qcom_rpm_regulator::State::Running {
                c.restore(&mut self.rpm.backend, self.host)
                    .await
                    .map_err(|_| ufs::Fault::Resource)?;
            }
        }
        Ok(())
    }
    async fn apply(&mut self, action: Action) -> ufs::Result<()> {
        match action {
            Action::Reset(Reset::Host, on) => self.gcc.reset(GCC_UFS_PHY_BCR, on).unwrap(),
            Action::Reset(Reset::Device, on) => self.pins.ufs_reset(on).unwrap(),
            Action::Gate(g, on) => {
                self.phy.gate(self.host, &mut self.rpm.backend, g, on).await;
                if let Some((id, demand)) = match g {
                    Gate::Reference => Some((REF, Demand::Gate)),
                    Gate::Auxiliary => Some((AUX, Demand::Rate(19_200_000))),
                    Gate::Rx(0) => Some((RX, Demand::Gate)),
                    Gate::Tx(0) => Some((TX, Demand::Gate)),
                    _ => None,
                } {
                    self.gcc
                        .set(
                            self.power,
                            self.host,
                            id,
                            if on { demand } else { Demand::Off },
                        )
                        .await
                        .unwrap();
                    if !on && id == TX && !self.interrupted {
                        self.interrupted = true;
                        hw::wait::delay(self.host, hw::time::ms(200)).await;
                    }
                }
            }
            Action::Rates(r) => {
                if r == HIGH && !self.slow_rate {
                    self.slow_rate = true;
                    self.power.delay = hw::time::ms(200);
                }
                self.gcc
                    .apply(self.power, self.host, &clocks(r))
                    .await
                    .unwrap();
                assert_eq!(self.gcc.rate(CORE), Ok(r.core));
                assert_eq!(self.gcc.rate(UNIPRO), Ok(r.unipro));
            }
            Action::Bandwidth(p) => {
                let next = bandwidth(self.table, p)?;
                // One lost RPM acknowledgement during HS gear change.
                // The recording service accepts the next attempt.
                if !self.replayed && p.map(Speed::from_mode) == Some(ACTIVE) {
                    self.rpm.backend.fail = Some((self.rpm.backend.sent.len() + 1, hw::Kind::Gone));
                    assert_eq!(
                        self.fabric.request(self.rpm, self.host, next).await,
                        Err(qcom_icc::Error::Gone)
                    );
                    assert_eq!(self.fabric.pending(), Some(&next));
                    assert_eq!(
                        self.fabric.committed().map(|x| x.unwrap().bandwidth),
                        vote(10)
                    );
                    self.fabric.retry(self.rpm, self.host).await.unwrap();
                    self.replayed = true;
                } else {
                    self.fabric
                        .request(self.rpm, self.host, next)
                        .await
                        .unwrap();
                }
                assert_eq!(self.fabric.pending(), None);
                assert_eq!(
                    self.fabric
                        .committed()
                        .map(|x| x.map_or(Bandwidth::ZERO, |v| v.bandwidth)),
                    next
                );
            }
            Action::Ice(_) => {}
        }
        (self.observe)(action)
    }
}

#[test]
fn qunipro_clock_and_bandwidth_lifetime() {
    let mut model = ModelConfig {
        rates: HIGH,
        ..ModelConfig::default()
    };
    model.host.lanes = 1;
    let mut powers = [[0x8001; 16]; 3];
    powers[1] = [0; 16];
    powers[2][15] = 0x80ff;
    model.host.features.power = Some(Box::new(powers));
    let cfg = qcom_cfg(&model);
    let s = Sim::new(QcomModel::new(model), DMA_BASE);
    let clock = Sim::new(Gcc::new(Block::Gcc), DMA_BASE);
    let mut gcc = Clocks::new(clock.mmio(), Config::new(Block::Gcc, Inputs::default()));
    let mut rails = Supplies::default();
    s.run(gcc.start(&mut rails, &s)).unwrap();
    let mem = Sim::new(Noc::default(), DMA_BASE);
    let system = Sim::new(Noc::default(), DMA_BASE);
    let mut icc = Fabric::<_, _, 2>::new(mem.mmio(), system.mmio(), Policy::HOLI).unwrap();
    let mut rpm = Service::default();
    let mut cc = BusClocks::default();
    s.run(icc.start(&mut rpm, &mut cc, &s)).unwrap();
    let paths = [
        Binding {
            client: 0,
            path: Path::new(MASTER_UFS_MEM, SLAVE_EBI).unwrap(),
            active_only: false,
        },
        Binding {
            client: 1,
            path: Path::new(MASTER_AMPSS_M0, SLAVE_UFS_MEM_CFG).unwrap(),
            active_only: true,
        },
    ];
    let rows = [
        (Speed::Min, vote(1)),
        (Speed::Pwm { gear: 1, lanes: 1 }, vote(10)),
        (ACTIVE, vote(6000)),
        (Speed::Max, vote(12_000)),
    ];
    let table = Table::new(&rows).unwrap();
    assert_eq!(bandwidth(table, Some(PaLayerAttr::default())), Ok(vote(1)));
    let missing = PaLayerAttr {
        gear_tx: 2,
        ..PaLayerAttr::AFTER_LINK_STARTUP
    };
    assert_eq!(
        bandwidth(table, Some(missing)),
        Err(Error::Invalid(Invalid::Bandwidth))
    );
    s.run(icc.ports(&mut cc, paths).unwrap().request(
        &mut rpm,
        &s,
        table.exact(Speed::Max).unwrap(),
    ))
    .unwrap();
    s.run(icc.sync(&mut rpm, &mut cc, &s)).unwrap();
    let [core, unipro] = clocks(HIGH);
    s.run(gcc.apply(
        &mut rails,
        &s,
        &[
            core,
            unipro,
            Edit {
                id: AHB,
                demand: Demand::Gate,
            },
            Edit {
                id: FABRIC,
                demand: Demand::Gate,
            },
        ],
    ))
    .unwrap();
    s.run(gcc.sync(&mut rails, &s)).unwrap();
    let pads = Sim::new(
        TlmmModel::new(qcom_tlmm_model::ModelConfig::default()),
        DMA_BASE,
    );
    let provider = Platform {
        phy: Phy::new(&s, &mut rpm.backend),
        pins: Pins::new(pads.mmio()),
        host: &s,
        observe: QcomModel::provider(&s),
        gcc: &mut gcc,
        power: &mut rails,
        fabric: icc.ports(&mut cc, paths).unwrap(),
        rpm: &mut rpm,
        table,
        replayed: false,
        interrupted: false,
        slow_rate: false,
        repairs: 0,
    };
    let mut host =
        Controller::new_qcom(s.mmio(), hw::Window::new(s.mmio(), PHY), provider, cfg).unwrap();
    let mut list = make_list(&s, &host);
    let mut tasks = make_tasks(&s, &host);
    let mut dev = make_dev(&s, &host);
    let profile = ufs::supplies::Config {
        vccq: None,
        ..PROFILE
    };
    let mut device = Rig::new(&s, profile);
    s.run(device.activate(&s)).unwrap();
    // The analogue rail is enabled but still settling. Do not skip
    // its outstanding vote on the next host operation.
    let t = cfg.timeouts;
    let pause = t.device_reset * 2 + t.host_reset + t.host_release + hw::time::us(1);
    assert_eq!(s.run_within(pause, host.enable(&s)), None);
    let pending = Some(Action::Gate(Gate::Analog, true));
    assert_eq!(host.platform().pending_resource(), pending);
    assert_eq!(
        s.run(host.recover_resources(&s)),
        Err(ufs::Fault::Resource.into())
    );
    assert_eq!(host.platform().pending_resource(), pending);
    let mut info = s
        .run(host.bring_up(&s, &mut list, &mut dev, &mut tasks))
        .unwrap();
    assert_eq!(Speed::from_mode(*host.pwr_info()), ACTIVE);
    assert_eq!(pads.with_device(|m, _| m.reg(UFS_RESET_IO)), 1);
    assert_eq!(device.device.state(), State::Active);
    assert!(host.platform().resources().replayed);
    assert_eq!(host.platform().pending_resource(), None);
    assert_eq!(host.platform().resources().repairs, 2);
    assert_eq!(host.platform().resources().gcc.enabled(TX), Ok(true));
    for rates in [LOW, HIGH] {
        if rates == HIGH {
            // Lose the future midway through the voltage ramp needed
            // for the higher GCC pair. Restore the committed pair and
            // retry without waking the link in between.
            assert_eq!(
                s.run_within(hw::time::ms(10), host.scale_clocks(&s, rates)),
                None
            );
            assert_eq!(
                host.platform().resources().gcc.state(),
                qcom_cc::State::Changing
            );
            assert!(host.platform().rate_pending());
            assert_eq!(
                host.platform().pending_resource(),
                Some(Action::Rates(rates))
            );
            assert!(s.with_device(|m, _| m.host().hibern8()));
        }
        s.run(host.scale_clocks(&s, rates)).unwrap();
        assert_eq!(host.platform().rates(), rates);
        assert_eq!(s.with_device(|m, _| m.rates()), rates);
    }
    let mut service = ufs::service::Slot::new(common::alloc(&s, 512));
    for (target, resume, cancel, phy) in [
        (Target::SLEEP, true, true, RuntimePhy::Retain),
        (Target::SLEEP, true, false, RuntimePhy::Retain),
        (Target::SLEEP, true, false, RuntimePhy::CollapseKeepPad),
        (Target::SLEEP, true, false, RuntimePhy::Collapse),
        (Target::PowerDown, true, false, RuntimePhy::CollapseKeepPad),
        (Target::PowerDown, false, false, RuntimePhy::Retain),
    ] {
        host.set_runtime_phy(phy).unwrap();
        let mut policy = host.maintenance(&s, &mut dev, &mut list, &info).unwrap();
        let level = s
            .run(policy.set_active_icc(profile.icc_limits(Currents::default())))
            .unwrap();
        assert_eq!(level.level, 14);
        let supply = s.run(policy.supply_policy()).unwrap();
        assert_eq!(supply.protected_luns(), Some(0));
        common::round_trip(&s, &mut list);
        let ports = PowerPorts {
            host: &mut host,
            list: &mut list,
            dev: &mut dev,
            tasks: &mut tasks,
            service: &mut service,
            info: &mut info,
        };
        let mut cycle = Session::new(ports, target, &[0]).unwrap();
        if cancel {
            // Cancel after disabling the TX clock, then reverse the
            // power transition. The old live prefix still includes TX.
            assert_eq!(s.run_within(hw::time::ms(100), cycle.suspend(&s)), None);
            assert_eq!(cycle.phase(), ufs::pm::Phase::Park);
            s.run(cycle.resume(&s)).unwrap();
            assert_eq!(host.platform().resources().repairs, 4);
            assert_eq!(host.platform().resources().gcc.enabled(TX), Ok(true));
            common::round_trip(&s, &mut list);
            continue;
        }
        let suspended = s.run(cycle.suspend(&s)).unwrap();
        assert!(!suspended.keep_vcc());
        s.run(device.suspend(&s, supply, suspended)).unwrap();
        let retained = target == Target::SLEEP;
        assert_eq!(
            device.device.state(),
            if retained {
                State::Retained
            } else {
                State::Off
            }
        );
        assert_eq!(
            device
                .service
                .get(Set::Active, config(3).resource, Key::LdoMode.code()),
            retained.then_some(Value::Word(4))
        );
        assert_eq!(
            device
                .service
                .get(Set::Active, config(1).resource, Key::Enable.code()),
            None
        );
        assert_eq!(
            pads.with_device(|m, _| m.reg(UFS_RESET_IO)),
            u32::from(retained)
        );
        s.with_device(|m, _| {
            assert_eq!(m.actions().last().unwrap().1, Action::Bandwidth(None));
            assert!(!m.gates().contains(&Gate::Tx(0)));
            if !retained || phy == RuntimePhy::Collapse {
                assert_eq!(m.gates(), []);
            } else if phy == RuntimePhy::CollapseKeepPad {
                assert_eq!(m.gates(), [Gate::Pad]);
            } else {
                assert_eq!(m.gates().len(), 8);
            }
        });
        if !resume {
            break;
        }
        s.run(device.activate(&s)).unwrap();
        s.run(cycle.resume(&s)).unwrap();
        assert_eq!(pads.with_device(|m, _| m.reg(UFS_RESET_IO)), 1);
        common::round_trip(&s, &mut list);
        let p = host.platform().resources();
        assert_eq!(
            p.fabric.committed().map(|x| x.unwrap().bandwidth),
            vote(6000)
        );
        for id in [REF, AUX, RX, TX] {
            assert_eq!(p.gcc.enabled(id), Ok(true));
        }
    }
    for id in [4, 5] {
        assert_eq!(
            rpm.backend
                .get(Set::Active, config(id).resource, Key::Enable.code()),
            None
        );
    }
    assert_eq!(icc.clients(), &[None; 2]);
    for id in [RX, TX, AUX, REF] {
        assert_eq!(gcc.enabled(id), Ok(false));
    }
    s.run(gcc.stop(&mut rails, &s)).unwrap();
    s.run(icc.stop(&mut rpm, &mut cc, &s)).unwrap();
    assert_eq!(rails.levels, [0, 0]);
}

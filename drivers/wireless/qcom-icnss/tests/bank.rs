//! Concurrent radio clients sharing RPM rails over GLINK and IPCC.
mod common;
use common::{CONFIG, Work, config, world};
use hci_uart::qca;
use hci_uart_model::{Model as Serial, ModelConfig, Pins, Profile};
use hw::{Hal, time::us};
use qcom_icnss::{Boot, Rail, Resource, Vote, power::Supply};
use qcom_icnss_model::{Platform, WLAN};
use qcom_rpm_regulator::{
    Config, Controller, Generation, Key, Scope, Type,
    demand::{Bank, Rail as Physical, Slot},
};
use qmi::wlfw::Mode;
use regulator::{LinearRange, demand::Consumer};
use rpm::{Rpm, Set};

const BT: [qca::Supply; 3] = [qca::Supply::CORE, qca::Supply::PA, qca::Supply::XTAL];
const WLAN_RAIL: [Rail; 3] = [Rail::CxMx, Rail::Rfa, Rail::Xo];
const RANGES: &[LinearRange] = &[LinearRange::new(500_000, 0, 60, 10_000)];

fn physical(rails: &mut [Controller<2>; 3]) -> [Physical<'_, 2>; 3] {
    rails
        .each_mut()
        .map(|rail| Physical::new(rail, RANGES, 10_000))
}
struct Shared {
    rails: [Controller<2>; 3],
    bt: [Slot; 3],
    wifi: [Slot; 3],
    wlan: [Supply; 3],
    p: Platform,
}
impl Shared {
    async fn new(bus: &mut impl Rpm, s: &impl Hal, p: Platform) -> Self {
        let mut rails = [1, 2, 3].map(|id| {
            Controller::new(Config {
                ty: Type::Ldo(Generation::Pmic5),
                resource: rpm::Resource::new(*b"ldoa", id),
                enable_time: us(5),
                slew_uv_per_us: 0,
            })
        });
        for r in &mut rails {
            r.start(bus, s).await.unwrap();
        }
        let [core, pa, xtal, cx, rfa, xo] = Bank::new(&mut physical(&mut rails), bus)
            .unwrap()
            .consumers([
                (0, 0, Scope::Both),
                (1, 0, Scope::Both),
                (2, 0, Scope::Both),
                (0, 1, Scope::Both),
                (1, 1, Scope::Both),
                (2, 1, Scope::Both),
            ])
            .unwrap();
        Self {
            rails,
            bt: [core, pa, xtal],
            wifi: [cx, rfa, xo],
            wlan: WLAN_RAIL.map(Supply::new),
            p,
        }
    }
    async fn bt(
        &mut self,
        bus: &mut impl Rpm,
        s: &impl Hal,
        rail: qca::Supply,
        level: qca::Level,
    ) -> bool {
        let i = BT.iter().position(|&r| r == rail).unwrap();
        let request = level.demand(Some((720_000, 800_000)), Some(7000));
        let mut regs = physical(&mut self.rails);
        let mut bank = Bank::new(&mut regs, bus).unwrap();
        self.bt[i].demand(&mut bank, s, request).await.is_ok()
    }
    async fn wifi(
        &mut self,
        bus: &mut impl Rpm,
        s: &impl Hal,
        resource: Resource,
        on: bool,
    ) -> bool {
        let Some(rail) = resource.rail() else {
            return self.p.change(resource, on);
        };
        let i = WLAN_RAIL.iter().position(|&r| r == rail).unwrap();
        let mut regs = physical(&mut self.rails);
        let mut bank = Bank::new(&mut regs, bus).unwrap();
        self.wlan[i]
            .change(&mut self.wifi[i], &mut bank, s, resource, on)
            .await
            .is_ok()
    }
    #[track_caller]
    fn check(&self, uv: [u32; 3], modes: [u32; 3]) {
        for (i, r) in self.rails.iter().enumerate() {
            for set in [Set::Active, Set::Sleep] {
                let actual = r.aggregate(set);
                assert_eq!(actual.get(Key::Enable), Some(1));
                assert_eq!(
                    actual.get(Key::Voltage),
                    Some(uv[i]),
                    "{i} {set:?} {:?}",
                    self.wlan[i].demand()
                );
                assert_eq!(actual.get(Key::LdoMode), Some(modes[i]));
            }
        }
    }
}

async fn exercise(bus: &mut impl Rpm, s: &impl Hal, bt_last: bool) {
    let (_, mut m, p) = world();
    let mut shared = Shared::new(bus, s, p).await;
    let mut work = Work::new();
    let mut cfg = config();
    cfg.power.rails[Rail::Xo as usize] = Some(Vote {
        voltage: Some((750_000, 810_000)),
        load: 1000,
        ..Vote::SWITCH
    });
    cfg.power.rails[Rail::Rfa as usize] = Some(Vote {
        voltage: Some((710_000, 800_000)),
        load: 5000,
        ..Vote::SWITCH
    });
    let mut wlan = work.controller(&cfg);
    let plan = qca::Plan {
        present: BT[0] | BT[1] | BT[2],
        retention: BT[0] | BT[1],
        enable: None,
        status: None,
    };
    let mut bt = qca::Power::new(plan, qca::PowerTiming::LINUX).unwrap();
    let mut u = Serial::new(ModelConfig::new(Profile::Qualcomm));
    let mut pins = Pins::default();
    bt.start(&mut u, s, &mut pins, &mut async |r, l| {
        shared.bt(bus, s, r, l).await
    })
    .await
    .unwrap();
    shared.check([720_000; 3], [4; 3]);
    wlan.start(&mut m, s, WLAN, &mut async |r, on| {
        shared.wifi(bus, s, r, on).await
    })
    .await
    .unwrap();
    shared.check([720_000, 720_000, 750_000], [7, 7, 4]);
    bt.retention(s, true, &mut async |r, l| shared.bt(bus, s, r, l).await)
        .await
        .unwrap();
    shared.check([700_000, 710_000, 750_000], [4; 3]);
    assert_eq!(
        wlan.wait_ready(&mut m, s, &mut async |r, on| shared
            .wifi(bus, s, r, on)
            .await)
            .await
            .unwrap(),
        Boot::Ready
    );
    // WLAN drops transient boot votes. Bluetooth retains two rails
    // at their minimum selector and keeps its crystal fully powered.
    shared.check([500_000, 500_000, 720_000], [4; 3]);
    wlan.enable(
        &mut m,
        s,
        &mut async |r, on| shared.wifi(bus, s, r, on).await,
        &CONFIG,
        Mode::Mission,
    )
    .await
    .unwrap();
    shared.check([500_000, 710_000, 750_000], [4; 3]);
    bt.retention(s, false, &mut async |r, l| shared.bt(bus, s, r, l).await)
        .await
        .unwrap();
    shared.check([720_000, 720_000, 750_000], [4, 7, 4]);
    if !bt_last {
        bt.stop(&mut u, s, &mut pins, &mut async |r, l| {
            shared.bt(bus, s, r, l).await
        })
        .await
        .unwrap();
        shared.check([500_000, 710_000, 750_000], [4; 3]);
    }
    wlan.stop(&mut m, s, &mut async |r, on| {
        shared.wifi(bus, s, r, on).await
    })
    .await
    .unwrap();
    wlan.after_reset(s, &mut async |r, on| shared.wifi(bus, s, r, on).await)
        .await
        .unwrap();
    assert_eq!(shared.p.held, []);
    if bt_last {
        shared.check([720_000; 3], [4; 3]);
        bt.stop(&mut u, s, &mut pins, &mut async |r, l| {
            shared.bt(bus, s, r, l).await
        })
        .await
        .unwrap();
    }
    for rail in &mut shared.rails {
        for set in [Set::Active, Set::Sleep] {
            assert_eq!(rail.aggregate(set).get(Key::Enable), None);
        }
        rail.stop(bus, s).await.unwrap();
    }
}

#[test]
fn physical_rails_across_two_radios() {
    for bt_last in [false, true] {
        let plan = probe::Removal::after(u64::MAX);
        let (sim, result) = qcom_rpm_model::link::run(&plan, &async |port, s| {
            let mut bytes = [0; 320];
            let mut endpoint =
                qcom_rpm::Controller::<8>::new(qcom_rpm_model::CONFIG, &mut bytes, &mut [])
                    .map_err(|e| e.kind())?;
            endpoint.start(s).map_err(|e| e.kind())?;
            Box::pin(exercise(&mut endpoint.bus(port), s, bt_last)).await;
            endpoint.stop(s).map_err(|e| e.kind())
        });
        result.unwrap();
        let trace = sim.records();
        assert_eq!(
            probe::audit::fences(&trace, qcom_ipcc::regs::IPCC).count(),
            0
        );
        assert_eq!(probe::audit::sync(&trace, qcom_ipcc::regs::IPCC).count(), 0);
        println!("{} accesses", plan.accesses());
    }
}

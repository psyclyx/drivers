//! Independent synthetic RPM consumer slots for the three UFS device rails.
use hw::{Diag, Sleep, time::us};
use qcom_rpm_regulator::{
    Config, Controller as Regulator, Generation, Scope, Type,
    demand::{Bank, Rail, Slot},
};
use regulator::{LinearRange, demand::Demand};
use rpm::Resource;
use rpm_model::Model;
use sim::{Device, Sim};
use ufs::{
    pm::Suspended,
    supplies::{Config as Policy, Io, Supplies, Timeouts},
};

const RANGE: &[LinearRange] = &[LinearRange::new(600_000, 0, 140, 20_000)];

pub(super) fn config(id: u32) -> Config {
    Config {
        resource: Resource::new(*b"ldoa", id),
        ty: Type::Ldo(Generation::Pmic5),
        enable_time: us(15),
        slew_uv_per_us: 5_000,
    }
}
pub(super) fn rails<const N: usize, const C: usize>(
    regulators: &mut [Regulator<C>; N],
) -> [Rail<'_, C>; N] {
    regulators.each_mut().map(|c| Rail::new(c, RANGE, 12_000))
}

const fn active(uv: u32, load: u32) -> Demand {
    Demand {
        enabled: true,
        voltage: Some((uv, uv)),
        load_ua: Some(load),
    }
}
pub(super) const PROFILE: Policy = Policy {
    vcc: Some(active(3_000_000, 200_000)),
    vccq: Some(Io::new(active(1_200_000, 30_000))),
    vccq2: Some(Io::new(active(1_800_000, 30_000))),
    timeouts: Timeouts::LINUX,
};

pub(super) struct Rig {
    pub(super) regulators: [Regulator<1>; 3],
    pub(super) service: Model,
    pub(super) device: Supplies<Slot>,
}

impl Rig {
    pub(super) fn new<D: Device>(h: &Sim<D>, cfg: Policy) -> Self {
        let mut service = Model::default();
        let mut regulators = [1, 2, 3].map(|id| Regulator::new(config(id)));
        for c in &mut regulators {
            h.run(c.start(&mut service, h)).unwrap();
        }
        let [core, io, io2] = Bank::new(&mut rails(&mut regulators), &mut service)
            .unwrap()
            .consumers([
                (0, 0, Scope::Both),
                (1, 0, Scope::Both),
                (2, 0, Scope::Both),
            ])
            .unwrap();
        let slots = [
            cfg.vcc.map(|_| core),
            cfg.vccq.map(|_| io),
            cfg.vccq2.map(|_| io2),
        ];
        let device = Supplies::new(cfg, slots).unwrap();
        Self {
            regulators,
            service,
            device,
        }
    }

    pub(super) async fn activate(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> ufs::Result<()> {
        let mut r = rails(&mut self.regulators);
        let mut bank = Bank::new(&mut r, &mut self.service).unwrap();
        self.device.activate(&mut bank, h).await
    }

    pub(super) async fn suspend(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        policy: ufs::supplies::Policy,
        pm: Suspended,
    ) -> ufs::Result<()> {
        let mut r = rails(&mut self.regulators);
        let mut bank = Bank::new(&mut r, &mut self.service).unwrap();
        self.device.suspend(&mut bank, h, policy, pm).await
    }
}

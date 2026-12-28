//! Ordering, removal at every access and `Send`.
use hw::{Kind, NopHal};
use probe::{Faulty, Removal, audit};
use qcom_crm::{Controller, Error};
use qcom_crm_model::{Model, ModelConfig};
use rpmh::{
    bcm::VALID,
    crm::{Client, Crm, Resource, Vote},
};
use sim::{DMA_BASE, Sim};

fn run(cfg: ModelConfig, plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let r = s
        .run_within(hw::time::s(20), async {
            let p = cfg.platform;
            let mut c = Controller::new(regs, p);
            c.start(&s)?;
            let kind = [Resource::Level, Resource::PassThrough][usize::from(!p.kinds[0])];
            for client in [Client::Software(p.software), Client::Hardware(1)] {
                for state in 0..2 {
                    let data = if p.kinds[0] { 3 } else { VALID | 3 };
                    let v = Vote {
                        client,
                        resource: kind,
                        index: 0,
                        state,
                        data,
                    };
                    c.vote(&s, v).await?;
                }
            }
            c.apply(&s, 1).await?;
            if p.kinds[0] {
                c.level(0)?;
            }
            c.restore()
        })
        .expect("stalled");
    (s, r)
}
#[test]
fn audit_and_removal() {
    for cfg in [ModelConfig::CAMERA, ModelConfig::DISPLAY, ModelConfig::PCIE] {
        let full = Removal::after(u64::MAX);
        let (s, r) = run(cfg, &full);
        r.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, &[]).count(), 0);
        assert_eq!(audit::sync(&trace, &[]).count(), 0);
        s.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
        println!("{} accesses", full.accesses());
        sim::sweep(full.accesses(), |k| {
            let r = run(cfg, &Removal::after(k)).1;
            assert_eq!(r.map_err(|e| e.kind()), Err(Kind::Gone), "at {k}");
        });
    }
}
#[test]
fn send() {
    let h = NopHal::new();
    let mut c = Controller::new(hw::testing::PresetMmio(&[]), ModelConfig::PCIE.platform);
    println!("controller {}", size_of_val(&c));
    let v = Vote {
        client: Client::Software(0),
        resource: Resource::Level,
        index: 0,
        state: 0,
        data: 0,
    };
    {
        let f = c.vote(&h, v);
        hw::testing::assert_send(&f);
        println!("vote {}", size_of_val(&f));
    }
    let f = c.apply(&h, 0);
    hw::testing::assert_send(&f);
    println!("apply {}", size_of_val(&f));
}

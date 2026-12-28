//! Ordering audit, surprise removal and `Send`.
mod common;
use common::fast;
use hw::{NopHal, testing::PresetMmio};
use probe::{Faulty, Removal, audit};
use qcom_rpmh_rsc::{Config, Controller, Error};
use qcom_rpmh_rsc_model::{Model, ModelConfig, map};
use rpmh::{Command, FastPath, Rpmh, Set};
use sim::{DMA_BASE, Sim};

fn run(cfg: ModelConfig, plan: &Removal) -> (Sim<Model>, Result<(), Error>) {
    let h = Sim::new(Model::new(cfg), DMA_BASE);
    let m = Faulty::new(h.mmio(), plan);
    let platform = Config {
        timeouts: fast(),
        ..cfg.platform
    };
    let r = h
        .run_within(hw::time::ms(100), async {
            let mut c = Controller::<_, 8, 8>::new(m, platform)?;
            c.start(&h)?;
            let v = [Command::new(0x4_0000, 1)];
            c.write(&h, Set::Sleep, &[Command::new(0x4_0000, 0)])
                .await?;
            if platform.hardware {
                c.write(&h, Set::Wake, &v).await?;
                c.hardware(&h, true).await?;
                c.write(&h, Set::Wake, &[Command::new(0x4_0000, 2)]).await?;
                c.flush(&h, None).await?;
                c.hardware(&h, false).await?;
            } else {
                c.write(&h, Set::Active, &v).await?;
                c.read(&h, 0x4_0000).await?;
                c.arm(&v)?;
                c.fire(&h, &[4], 1).await?;
                h.sleep(hw::time::us(300)).await;
                c.flush(&h, None).await?;
            }
            c.stop(&h)
        })
        .expect("hung");
    (h, r)
}
#[test]
fn audit_and_removal() {
    for cfg in [ModelConfig::APPS, ModelConfig::CAMERA] {
        let plan = Removal::after(u64::MAX);
        let (h, r) = run(cfg, &plan);
        r.unwrap();
        let trace = h.records();
        assert_eq!(audit::fences(&trace, map(&cfg.platform)).count(), 0);
        assert_eq!(audit::sync(&trace, map(&cfg.platform)).count(), 0);
        println!("{} accesses", plan.accesses());
        sim::sweep(plan.accesses() + 1, |k| {
            let removal = Removal::after(k);
            match run(cfg, &removal).1 {
                Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
                Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
            }
        });
    }
}
#[test]
fn send() {
    let h = NopHal::new();
    let regs = PresetMmio(&[(0, 0x0003_0000), (0x0c, 16 << 27 | 8 << 12)]);
    let mut c = Controller::<_, 64, 64>::new(regs, Config::SM8850_APPS).unwrap();
    println!("controller {}", size_of_val(&c));
    c.start(&h).unwrap();
    let v = [Command::new(0x4_0000, 1)];
    {
        let f = c.write(&h, Set::Active, &v);
        hw::testing::assert_send(&f);
        println!("write {}", size_of_val(&f));
    }
    {
        let f = c.batch(&h, Set::Active, &v, &[1]);
        hw::testing::assert_send(&f);
        println!("batch {}", size_of_val(&f));
    }
    {
        let f = c.flush(&h, None);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
    let f = c.fire(&h, &[1], 1);
    hw::testing::assert_send(&f);
    println!("fire {}", size_of_val(&f));
}

//! Real register path, audit and removal after every access.
use csi2::{Lanes, Link, Phy};
use exynos_csiphy::{Channel, Config, Profile, Settle};
use exynos_csiphy::{Controller, Error, Result, regs::SLICE};
use exynos_csiphy_model::{BIAS, ModelConfig, PhyModel, SYSREG};
use hw::Window;
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use sim::DMA_BASE;
use sim::Sim;
fn link(phy: Phy) -> Link {
    Link::new(Lanes::new(phy, &[0, 1]).unwrap(), 1_200_000_000).unwrap()
}
fn world() -> Sim<PhyModel> {
    Sim::new(
        PhyModel::new(ModelConfig {
            reset_n: 0x2010,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}
use exynos_csiphy::{Bank, Parameter, Trim};

async fn path<M: Mmio>(s: &Sim<PhyModel>, m: M) -> Result<()> {
    let ch = Channel::contiguous(Profile::Dc80, &m, Some(2));
    let mut c = Controller::new(
        [ch],
        Window::new(&m, BIAS),
        Window::new(&m, SYSREG),
        |_| Ok(()),
        Config::default(),
    )?;
    c.start(s, 0, link(Phy::Dphy), Settle::Lpe4).await?;
    c.stop(s, 0)?;
    let trim = Trim {
        bank: Bank::Data(1),
        parameter: Parameter::Recovery,
        mask: 0x70,
        value: 0x20,
    };
    c.start_with(s, 0, link(Phy::Cphy), Settle::Lpe4, &[trim])
        .await?;
    c.stop(s, 0)
}
fn run(k: u64) -> u64 {
    let s = world();

    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(100), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, SLICE).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, SLICE).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn clean_path() {
    assert!(run(u64::MAX) > 110);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("exynos_csiphy removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}
#[test]
fn futures_are_send_and_bounded() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    fn measured(f: impl core::future::Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let h = NopHal::new();
    let ch = Channel::contiguous(Profile::Dc80, ZeroMmio, Some(2));
    let mut c = Controller::new([ch], ZeroMmio, ZeroMmio, |_| Ok(()), Config::default()).unwrap();
    let sizes = [
        measured(c.start(&h, 0, link(Phy::Dphy), Settle::Lpe4)),
        measured(c.start_with(&h, 0, link(Phy::Cphy), Settle::Lpe4, &[])),
    ];
    eprintln!("exynos_csiphy future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

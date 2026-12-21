//! Real register path, audit and removal after every access.
use csi2::{Lanes, Phy, Raw};
use hw::Window;
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_tpg::{Config, Pattern, Slot};
use qcom_tpg::{Controller, Error, Result, regs::TPG};
use qcom_tpg_model::{ModelConfig, TOP_BASE, TpgModel};
use sim::DMA_BASE;
use sim::Sim;
const SLOT: Slot = Slot {
    width: 8,
    height: 2,
    raw: Raw::Bits10,
    pattern: Pattern::Incrementing,
};
fn cfg() -> Config {
    Config::new(1, Lanes::new(Phy::Cphy, &[2, 0, 1]).unwrap(), 2, SLOT)
}
fn world() -> Sim<TpgModel> {
    Sim::new(
        TpgModel::new(ModelConfig {
            mux: 0x10,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    )
}

async fn path<M: Mmio>(s: &Sim<TpgModel>, m: M) -> Result<()> {
    let mut c = Controller::new(&m, Window::new(&m, TOP_BASE), cfg())?;
    c.start(s).await?;
    c.stop(s).await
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
        assert_eq!(audit::fences(&t, TPG).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, TPG).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 26);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_tpg removal sweep over {count} accesses");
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
    let mut c = Controller::new(ZeroMmio, ZeroMmio, cfg()).unwrap();
    let sizes = [measured(c.start(&h)), measured(c.stop(&h))];
    eprintln!("qcom_tpg future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

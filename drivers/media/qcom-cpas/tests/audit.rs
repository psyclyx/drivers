//! Real register path, audit and removal after every access.
use hw::Window;
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_cpas::Config;
use qcom_cpas::{Controller, Error, Result, regs::NOC};
use qcom_cpas_model::{CpasModel, Fault as Injection, ModelConfig, TOP_BASE};
use sim::DMA_BASE;
use sim::Sim;
fn cfg() -> Config {
    Config {
        verify_active: true,
        ..Config::default()
    }
}
fn world() -> Sim<CpasModel> {
    Sim::new(CpasModel::new(ModelConfig::default()), DMA_BASE)
}

async fn path<M: Mmio>(s: &Sim<CpasModel>, m: M) -> Result<()> {
    let mut c = Controller::new(Window::new(&m, TOP_BASE), &m, cfg())?;
    c.start(s).await?;
    c.poll(s)?;
    s.with_device(|m, _| m.inject(Injection::Slave([u32::MAX; 8])));
    c.on_irq(s, c.irq_handle().take_irq())?;
    c.stop(s).await?;
    s.with_device(|m, _| m.power(true));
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
        assert_eq!(audit::fences(&t, NOC).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, NOC).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 70);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_cpas removal sweep over {count} accesses");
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
    eprintln!("qcom_cpas future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

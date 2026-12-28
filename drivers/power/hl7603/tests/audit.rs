//! The real CCI adapter, and removal at every register access.
use hl7603::{Config, Controller, CurrentLimit, Error, Output, Path, Result, Switching};
use hl7603_model::{Model, ModelConfig};
use hw::{Mmio, time::ms};
use i2c::Addr;
use probe::{Faulty, Removal, audit};
use qcom_cci::{Config as HostConfig, Controller as Host, Master::M0, Speed, Timing, regs::CCI};
use qcom_cci_model::{CciModel, ModelConfig as HostModel};
use sim::{DMA_BASE, Sim};

const ADDR: Addr = Addr::new(0x75);
const INPUT: u32 = 37_500_000;
fn config() -> Config {
    Config {
        address: ADDR,
        output: Output::exact(3400).unwrap(),
        ceiling: Output::exact(3600).unwrap(),
        current: CurrentLimit::exact(5000).unwrap(),
        switching: Switching::ForcedPwm,
    }
}
fn bus_error(e: qcom_cci::Error) -> Error {
    assert_eq!(e, qcom_cci::Error::Gone);
    Error::Gone
}
async fn path<M: Mmio>(s: &Sim<CciModel>, m: M) -> Result<()> {
    let cfg = HostConfig::new(INPUT, [Timing::linux(INPUT, Speed::Fast), None]);
    let mut host = Host::new(m, cfg).map_err(bus_error)?;
    host.start(s).await.map_err(bus_error)?;
    let mut b = host.port(M0);
    let mut c = Controller::new(config())?;
    c.start(&mut b, s).await?;
    c.set_output(&mut b, s, Output::exact(3600)?).await?;
    assert_eq!(c.status(&mut b, s).await?, Path::Bypass);
    c.stop(s);
    host.stop(s).await.map_err(bus_error)
}
fn run(k: u64) -> u64 {
    let mut model = CciModel::new(HostModel::default());
    model
        .bus_mut(M0)
        .attach(ADDR, Model::new(ModelConfig::default()));
    let s = Sim::new(model, DMA_BASE);
    let plan = Removal::after(k);
    let r = s
        .run_within(ms(1000), path(&s, Faulty::new(s.mmio(), &plan)))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        r.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, CCI).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, CCI).collect::<Vec<_>>(), []);
    } else {
        match r {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "{k}"),
        }
    }
    plan.accesses()
}

#[test]
fn removal_at_every_access() {
    let count = run(u64::MAX);
    eprintln!("hl7603 over CCI removal sweep over {count} accesses");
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
    let cfg = HostConfig::new(INPUT, [Timing::linux(INPUT, Speed::Fast), None]);
    let mut host = Host::new(ZeroMmio, cfg).unwrap();
    let mut b = host.port(M0);
    let h = NopHal::new();
    let mut c = Controller::new(config()).unwrap();
    let sizes = [
        measured(c.start(&mut b, &h)),
        measured(c.set_output(&mut b, &h, Output::decode(3))),
        measured(c.status(&mut b, &h)),
    ];
    eprintln!("hl7603 future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

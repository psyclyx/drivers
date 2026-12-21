//! Real CCI command RAM, bus target and removal at every register access.
//! The adapter uses CPU FIFO accesses only.

use at24::{Chip, Config};
use at24::{Controller, Error, Result};
use at24_model::{ModelConfig, install};
use hw::{Mmio, time::ms};
use i2c::Addr;
use probe::{Faulty, Removal, audit};
use qcom_cci::{Config as HostConfig, Controller as Host, Master::M0, Speed, Timing, regs::CCI};
use qcom_cci_model::{CciModel, ModelConfig as HostModel};
use sim::{DMA_BASE, Sim};
const BASE: Addr = Addr::new(0x50);
fn bus_error(e: qcom_cci::Error) -> Error {
    assert_eq!(e, qcom_cci::Error::Gone);
    Error::Gone
}

async fn path<M: Mmio>(s: &Sim<CciModel>, m: M) -> Result<()> {
    let input = 37_500_000;
    let cfg = HostConfig::new(input, [Timing::linux(input, Speed::Fast), None]);
    let mut host = Host::new(m, cfg).map_err(bus_error)?;
    host.start(s).await.map_err(bus_error)?;
    let mut bus = host.port(M0);
    let mut cfg = Config::new(BASE, Chip::C08);
    cfg.page_size = 16;
    let mut c = Controller::new(cfg)?;
    c.start(&mut bus, s).await?;
    c.write(&mut bus, s, 254, &[1, 2, 3]).await?;
    let mut out = [0; 3];
    c.read(&mut bus, s, 254, &mut out).await?;
    assert_eq!(out, [1, 2, 3]);
    c.stop(&mut bus, s).await?;
    host.stop(s).await.map_err(bus_error)
}

fn run(k: u64) -> u64 {
    let mut model = CciModel::new(HostModel::default());
    let mut cfg = ModelConfig::new(BASE, Chip::C08, 16);
    cfg.cycle = ms(1);
    install(model.bus_mut(M0), cfg).unwrap();
    let s = Sim::new(model, DMA_BASE);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(1000), path(&s, regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let t = s.records();
        assert_eq!(audit::fences(&t, CCI).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, CCI).collect::<Vec<_>>(), []);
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
    assert!(run(u64::MAX) > 60);
}

#[test]
fn surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("at24 over CCI removal sweep over {count} accesses");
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
    let input = 37_500_000;
    let cfg = HostConfig::new(input, [Timing::linux(input, Speed::Fast), None]);
    let mut host = Host::new(ZeroMmio, cfg).unwrap();
    let mut bus = host.port(M0);
    let h = NopHal::new();
    let mut c = Controller::new(Config::new(BASE, Chip::C08)).unwrap();
    let sizes = [
        measured(c.start(&mut bus, &h)),
        measured(c.read(&mut bus, &h, 0, &mut [0; 16])),
        measured(c.write(&mut bus, &h, 0, &[1; 16])),
        measured(c.stop(&mut bus, &h)),
    ];
    eprintln!("at24 future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

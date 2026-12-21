//! Real CCI command RAM, bus target and removal at every register access.
//! The adapter uses CPU FIFO accesses only.

use hw::Bound;
use hw::{Mmio, time::ms};
use i2c::Addr;
use lm3644::{Budget, Config, Flags, Limits, Request, Strobe};
use lm3644::{Controller, Error, Result};
use lm3644_model::{FlashModel, ModelConfig};
use probe::{Faulty, Removal, audit};
use qcom_cci::{Config as HostConfig, Controller as Host, Master::M0, Speed, Timing, regs::CCI};
use qcom_cci_model::{CciModel, ModelConfig as HostModel};
use sim::{DMA_BASE, Sim};
const ADDR: Addr = Addr::new(0x62);
const LIMITS: Limits = Limits {
    flash: Budget {
        channel_ua: [650_000, 450_000],
        total_ua: 820_000,
    },
    torch: Budget {
        channel_ua: [100_000, 120_000],
        total_ua: 165_000,
    },
    timeout_ms: 400,
};
const PULSE: Request = Request::Flash {
    ua: [100_000, 150_000],
    timeout_ms: 10,
    strobe: Strobe::Software,
};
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
    let mut c = Controller::new(Config::new(ADDR, LIMITS))?;
    c.start(&mut bus, s).await?;
    c.apply(&mut bus, s, PULSE).await?;
    let report = c.wait_flash(&mut bus, s, Bound::new(ms(20), ms(5))).await?;
    assert!(report.flags.contains(Flags::TIMEOUT));
    c.stop(&mut bus, s).await?;
    host.stop(s).await.map_err(bus_error)
}

fn run(k: u64) -> u64 {
    let mut model = CciModel::new(HostModel::default());
    model
        .bus_mut(M0)
        .attach(ADDR, FlashModel::new(ModelConfig::default()));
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
    eprintln!("lm3644 over CCI removal sweep over {count} accesses");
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
    let mut c = Controller::new(Config::new(ADDR, LIMITS)).unwrap();
    let sizes = [
        measured(c.start(&mut bus, &h)),
        measured(c.apply(&mut bus, &h, PULSE)),
        measured(c.wait_flash(&mut bus, &h, Bound::new(ms(20), ms(5)))),
        measured(c.stop(&mut bus, &h)),
    ];
    eprintln!("lm3644 future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

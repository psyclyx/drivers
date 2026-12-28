//! The sensor behind a CCI master: audits, removal at every register
//! access and future sizes. The adapter uses its FIFO only.
use hw::{Bound, Mmio, time::ms};
use i2c::Addr;
use probe::{Faulty, Removal, audit};
use qcom_cci::{Config as HostConfig, Controller as Host, Master::M1, Speed, Timing, regs::CCI};
use qcom_cci_model::{CciModel, ModelConfig as HostModel};
use sim::{DMA_BASE, Sim};
use tof8806::{Config, Controller, Error, Result, Thresholds};
use tof8806_model::{ModelConfig, TofModel};

const ADDR: Addr = Addr::new(0x41);
const FRAME: Bound = Bound::new(ms(200), ms(20));
const LIMITS: Thresholds = Thresholds {
    persistence: 0,
    low_mm: 0,
    high_mm: 0xffff,
};

fn bus_error(e: qcom_cci::Error) -> Error {
    assert_eq!(e, qcom_cci::Error::Gone);
    Error::Gone
}
fn host_config() -> HostConfig {
    // linux: infiniti-24831.dts qcom,cci0, 37.5 MHz, target on master 1.
    let input = 37_500_000;
    HostConfig::new(input, [None, Timing::linux(input, Speed::Fast)])
}

async fn path<M: Mmio>(s: &Sim<CciModel>, m: M) -> Result<()> {
    let mut host = Host::new(m, host_config()).map_err(bus_error)?;
    host.start(s).await.map_err(bus_error)?;
    let mut bus = host.port(M1);
    let mut c = Controller::new(Config::new(ADDR))?;
    c.start(&mut bus, s).await?;
    c.thresholds(&mut bus, s, Some(LIMITS)).await?;
    c.calibrate(&mut bus, s, 900).await?;
    c.measure(&mut bus, s).await?;
    let f = c.wait_frame(&mut bus, s, FRAME).await?;
    assert_eq!(f.distance_mm, 640);
    c.stop(&mut bus, s).await?;
    host.stop(s).await.map_err(bus_error)
}

fn run(k: u64) -> u64 {
    let mut model = CciModel::new(HostModel::default());
    model
        .bus_mut(M1)
        .attach(ADDR, TofModel::new(ModelConfig::default()));
    let s = Sim::new(model, DMA_BASE);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(2000), path(&s, regs))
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
fn surprise_removal() {
    let count = run(u64::MAX);
    assert!(count > 60);
    eprintln!("tof8806 over CCI removal sweep over {count} accesses");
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
    fn measured(f: impl Future + Send) -> usize {
        assert_send(&f);
        let size = core::mem::size_of_val(&f);
        drop(f);
        size
    }
    let mut host = Host::new(ZeroMmio, host_config()).unwrap();
    let mut bus = host.port(M1);
    let h = NopHal::new();
    let mut c = Controller::new(Config::new(ADDR)).unwrap();
    let sizes = [
        measured(c.start(&mut bus, &h)),
        measured(c.measure(&mut bus, &h)),
        measured(c.service(&mut bus, &h)),
        measured(c.wait_frame(&mut bus, &h, FRAME)),
        measured(c.calibrate(&mut bus, &h, 900)),
        measured(c.thresholds(&mut bus, &h, None)),
        measured(c.stop(&mut bus, &h)),
    ];
    eprintln!("tof8806 future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

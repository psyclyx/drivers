//! The real CCI adapter, and removal at every register access.
mod common;
use common::{ADDR, GOOD, LIMITS, Pins};
use hw::{Mmio, time::ms};
use nu1669::{Config, Controller, Error, Fault, Message, Result, State};
use nu1669_model::{Model, ModelConfig};
use probe::{Faulty, Removal, audit};
use qcom_cci::{Config as HostConfig, Controller as Host, Master::M0, Speed, Timing, regs::CCI};
use qcom_cci_model::{CciModel, ModelConfig as HostModel};
use sim::{DMA_BASE, Sim};

const INPUT: u32 = 37_500_000;
fn bus_error(e: qcom_cci::Error) -> Error {
    assert_eq!(e, qcom_cci::Error::Gone);
    Error::Gone
}
async fn path<M: Mmio>(s: &Sim<CciModel>, regs: M, c: &mut Controller, p: &mut Pins) -> Result<()> {
    let cfg = HostConfig::new(INPUT, [Timing::linux(INPUT, Speed::Fast), None]);
    let mut host = Host::new(regs, cfg).map_err(bus_error)?;
    host.start(s).await.map_err(bus_error)?;
    let mut b = host.port(M0);
    c.start(&mut b, s, &mut p.lend()).await?;
    c.set_output(&mut b, s, 12_000).await?;
    c.send(&mut b, s, Message::Identity(5)).await?;
    c.direct(&mut b, s, &mut p.lend()).await?;
    c.supervise(&mut b, s, &mut p.lend()).await?;
    c.service(&mut b, s, &mut p.lend()).await?;
    c.shutdown(&mut b, s, &mut p.lend()).await?;
    host.stop(s).await.map_err(bus_error)
}
fn run(k: u64) -> u64 {
    let mut target = Model::new(ModelConfig::default());
    target.measure(GOOD);
    let mut model = CciModel::new(HostModel::default());
    model.bus_mut(M0).attach(ADDR, target);
    let s = Sim::new(model, DMA_BASE);
    let plan = Removal::after(k);
    let mut chip = Controller::new(Config::new(ADDR, LIMITS)).unwrap();
    let mut pins = Pins::default();
    let got = s
        .run_within(
            ms(5000),
            path(&s, Faulty::new(s.mmio(), &plan), &mut chip, &mut pins),
        )
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        got.unwrap();
        let log = s.records();
        assert_eq!(audit::fences(&log, CCI).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&log, CCI).collect::<Vec<_>>(), []);
    } else {
        match got {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert!(
                matches!(e, Error::Gone | Error::Device(Fault::Bus(_))),
                "{k}: {e:?}"
            ),
        }
    }
    // A caller that sees an error in a running state shuts down. The bus
    // is dead by then and RX enable must still be released.
    if matches!(chip.state(), State::Receiving | State::Direct) {
        let mut dead = i2c_model::SimI2c::default();
        dead.vanish();
        let stop = s.run_within(ms(1000), chip.shutdown(&mut dead, &s, &mut pins.lend()));
        assert_eq!(stop, Some(Err(Error::Gone)));
    }
    assert!(!pins.enabled(), "RX enabled after removal at {k}");
    plan.accesses()
}

#[test]
fn removal_at_every_access_releases_rx_enable() {
    let count = run(u64::MAX);
    eprintln!("nu1669 over CCI removal sweep over {count} accesses");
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
    let mut pins = Pins::default();
    let mut rx = pins.lend();
    let mut c = Controller::new(Config::new(ADDR, LIMITS)).unwrap();
    let data = [0x55; 32];
    let sizes = [
        measured(c.start(&mut b, &h, &mut rx)),
        measured(c.direct(&mut b, &h, &mut rx)),
        measured(c.supervise(&mut b, &h, &mut rx)),
        measured(c.service(&mut b, &h, &mut rx)),
        measured(c.shutdown(&mut b, &h, &mut rx)),
        measured(c.program(&mut b, &h, nu1669::Image::new(&data).unwrap())),
    ];
    eprintln!("nu1669 future sizes {sizes:?}");
    assert!(sizes.iter().all(|s| *s < 4096));
}

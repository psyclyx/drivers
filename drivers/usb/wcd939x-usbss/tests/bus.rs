//! The phone's bus, `i2c@a8c000`: a shared serial engine behind the
//! external DMA, with writes split into chained descriptors
//! (`qcom,shared`, `qcom,split-tx-dma-tre`).
mod common;
use common::ADDRESS;
use hw::{Mmio, time::ms};
use probe::{Faulty, Removal, audit};
use qcom_geni::{self as adapter, DmaController, Gsi, Payloads};
use qcom_geni_model::GeniModel;
use qcom_gpi::{Buffers, Controller as Gpi, regs::GPII};
use qcom_gpi_model::Model;
use sim::{DMA_BASE, Sim};
use wcd939x_usbss::{Cable, Config, Controller, Error, Mode, Orientation, Power, regs::Reg};
use wcd939x_usbss_model::{ModelConfig, Switch};

const ADAPTER: adapter::Config =
    adapter::Config::sm8850(adapter::Protocol::I2c { hz: 400_000 }, 19_200_000);

fn world() -> (Sim<GeniModel>, Sim<Model>) {
    let se = GeniModel::new(qcom_geni_model::ModelConfig {
        gsi_only: true,
        ..qcom_geni_model::ModelConfig::new(3)
    });
    // The DMA model passes time to its targets, so the switch wakes as
    // slowly as the real one.
    let mut dma = Model::default();
    dma.i2c = Switch::new(ModelConfig::default()).bus(ADDRESS);
    (Sim::new(se, DMA_BASE), Sim::new(dma, DMA_BASE))
}
fn transport(e: adapter::Error) -> Error {
    assert_eq!(e, adapter::Error::Gone);
    Error::Gone
}
async fn session(s: &Sim<Model>, se: impl Mmio, gpi: impl Mmio, split: bool) -> Result<(), Error> {
    let rings = Buffers {
        tx: s.alloc(256, 256),
        rx: s.alloc(256, 256),
        events: s.alloc(256, 256),
    };
    let protocol = dma::gpi::Protocol::I2c;
    let engine = Gpi::new(gpi, rings, qcom_gpi::Config::new(3, protocol)).unwrap();
    let mut link = Gsi::new(engine, true);
    if split {
        link = link.split();
    }
    let data = Payloads {
        tx: s.alloc(64, 64),
        rx: s.alloc(64, 64),
    };
    let mut b = DmaController::new(se, link, s, data, ADAPTER).unwrap();
    b.start(s).await.map_err(transport)?;
    let mut c = Controller::new(Config::new(ADDRESS))?;
    c.start(&mut b, s).await?;
    c.request(&mut b, s, Mode::Standby).await?;
    c.attach(&mut b, s, Cable::Aux(Orientation::Cc2)).await?;
    assert!(!c.check(&mut b, s).await?);
    c.detach(&mut b, s, Cable::Aux(Orientation::Cc2)).await?;
    c.attach(&mut b, s, Cable::Headset).await?;
    c.audio_power(&mut b, s, Power::Playback).await?;
    c.detach(&mut b, s, Cable::Headset).await?;
    c.stop(&mut b, s).await?;
    b.stop(s).await.map_err(transport)
}
/// Every register of the switch after a session.
fn registers(split: bool) -> Vec<(Reg, u8)> {
    let (se, s) = world();
    s.run_within(ms(3000), session(&s, se.mmio(), s.mmio(), split))
        .expect("bounded")
        .unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, GPII).count(), 0);
    assert_eq!(audit::sync(&trace, GPII).count(), 0);
    s.with_device(|m, _| {
        assert!(!m.locked());
        let writes: Vec<_> = m
            .fetched
            .iter()
            .filter(|(channel, w)| *channel == 0 && matches!(w[3] >> 16, 0x10 | 0x11))
            .collect();
        assert!(writes.len() > 50);
        // The switch's writes are short: with the property they never
        // leave the descriptors.
        let kind = if split { 0x11 } else { 0x10 };
        assert!(writes.iter().all(|(_, w)| w[3] >> 16 == kind));
        m.i2c.target_mut::<Switch>(ADDRESS).unwrap().all()
    })
}
#[test]
fn the_switch_ends_up_the_same_with_split_writes() {
    assert_eq!(registers(true), registers(false));
}
#[test]
fn removal_of_the_dma_at_every_access() {
    let run = |k| {
        let (se, s) = world();
        let plan = Removal::after(k);
        let m = Faulty::new(s.mmio(), &plan);
        let r = s
            .run_within(ms(3000), session(&s, se.mmio(), m, true))
            .expect("bounded");
        (r, plan.accesses(), plan.lost_reads())
    };
    let (clean, n, _) = run(u64::MAX);
    clean.unwrap();
    println!("{n} DMA accesses");
    for k in 0..=n {
        match run(k) {
            (Ok(()), _, lost) => assert_eq!(lost, 0, "k={k}"),
            (Err(e), ..) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

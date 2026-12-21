//! Paired DMA controller and SPI engine fixture for client integration tests.
//! Uses two simulated, independently leased request lines in a 36-bit window.
use super::{Model, ModelConfig as Link, SPI};
use crate::{ModelConfig, UsiModel};
use dma::Payloads;
use exynos_usi::{Config, Controller, DmaConfig, DmaController, State};
use hw::{BusAddr, Window};
use pl330::Token;
use pl330_model::{Pl330Model, windows};
use sim::{Sim, SimDma, SimMmio};

/// Synthetic request lines and FIFO mapping.
pub const LINES: Link = Link {
    base: BusAddr(0x000b_4000_0000),
    tx: 5,
    rx: 7,
};
/// Shared simulation with instruction and payload memory.
pub type World = Sim<Model>;
/// Leased channel provider.
pub type Engine = pl330::Controller<Window<SimMmio<Model>>, SimDma<Model>>;
/// SPI adapter with live DMA buffers.
pub type Bus<'a> = DmaController<'a, Window<SimMmio<Model>>, Engine, World, SimDma<Model>>;
/// Connect an SPI target bus to both models.
#[must_use]
pub fn world(cfg: Config, targets: spi_model::TargetBus) -> World {
    let mut usi = UsiModel::new(ModelConfig {
        protocol: cfg.protocol,
    });
    usi.spi = targets;
    let dma = Pl330Model::new(pl330_model::ModelConfig::default());
    Sim::new(Model::new(usi, dma, LINES), BusAddr(0x000a_1234_0000))
}
/// Instruction slots and engine quirks.
#[must_use]
pub fn config() -> pl330::Config {
    pl330::Config {
        channels: 3,
        quirks: pl330::Quirks::SAMSUNG,
        ..pl330::Config::new(512)
    }
}
/// Aligned transmit and receive buffers.
#[must_use]
pub fn data(s: &World, len: usize) -> Payloads<SimDma<Model>> {
    Payloads {
        tx: s.alloc(len, 64),
        rx: s.alloc(len, 64),
    }
}
/// Initialize PL330, lease channels and configure the port.
pub fn start(s: &World, cfg: Config, capacity: usize) -> (Bus<'_>, [Token; 2]) {
    let (core, ext) = windows(s.mmio());
    let mut engine = pl330::Controller::new(core, Some(ext), s.alloc(1024, 64), config()).unwrap();
    s.run(engine.start(s)).unwrap();
    let tx = engine.allocate(Some(LINES.tx)).unwrap();
    let rx = engine.allocate(Some(LINES.rx)).unwrap();
    let port = Controller::new(Window::new(s.mmio(), SPI), cfg).unwrap();
    let mut c = DmaController::new(
        port,
        engine,
        s,
        data(s, capacity),
        DmaConfig::new(LINES.base, tx, rx),
    )
    .unwrap();
    s.run(c.start(s)).unwrap();
    (c, [tx, rx])
}
/// Stop, release the leases and check provider invariants.
pub fn finish(s: &World, mut c: Bus<'_>, [tx, rx]: [Token; 2]) {
    s.run(c.stop(s)).unwrap();
    assert!(!c.active());
    let (_buffers, mut engine, port) = c.into_buffers();
    assert_eq!(port.state(), State::Stopped);
    engine.release(tx).unwrap();
    engine.release(rx).unwrap();
    s.run(engine.stop(s)).unwrap();
    assert!(!s.irq_asserted());
    s.with_device(|m, _| assert!(m.dma.violations().is_empty(), "{:?}", m.dma.violations()));
}

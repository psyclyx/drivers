//! Bring-up scenarios against the model: attach, `init`'s sequence, the
//! cells, the clock divider, latency tolerance, suspend and resume.

mod common;

use common::*;
use hw::{PciConfig, PciId, PciKey, Window};
use intel_lpss::regs::{
    LPSS_PRIV_ACTIVELTR, LPSS_PRIV_CLOCK_PARAMS, LPSS_PRIV_IDLELTR, LPSS_PRIV_REMAP_ADDR,
    LPSS_PRIV_REMAP_ADDR_HI, LPSS_PRIV_RESETS, LPSS_PRIV_SSP_REG,
};
use intel_lpss::{
    Config, Controller, Error, Function, LPSS_PRIV_OFFSET, Quirks, State, Unsupported,
};
use intel_lpss_model::{LpssModel, ModelConfig};
use sim::{DMA_BASE, Sim};

/// BAR-relative offset of a private register.
fn p(r: usize) -> usize {
    LPSS_PRIV_OFFSET + r
}

#[test]
fn attach_identifies_the_function_and_writes_nothing() {
    for (m, f) in [
        (ModelConfig::i2c(), Function::I2c),
        (ModelConfig::uart(), Function::Uart),
        (ModelConfig::spi(), Function::Spi),
    ] {
        let (sim, lpss) = world(m);
        assert_eq!(lpss.function(), f);
        assert!(lpss.has_idma());
        assert!(sim::trace::only_reads(&sim.trace()));
        assert_eq!(lpss.state(), State::New);
    }
    let (_, lpss) = world(ModelConfig {
        no_idma: true,
        ..ModelConfig::spi()
    });
    assert!(!lpss.has_idma());
    assert_eq!(lpss.cells().idma, None);
}

#[test]
fn an_unknown_type_is_refused() {
    let sim = Sim::new(
        LpssModel::plain(ModelConfig {
            raw_type: Some(5),
            ..ModelConfig::i2c()
        }),
        DMA_BASE,
    );
    let e = Controller::new(Window::new(sim.mmio(), LPSS_PRIV_OFFSET), cfg(ADL_I2C)).err();
    assert_eq!(e, Some(Error::Unsupported(Unsupported::Type(5))));
}

#[test]
fn init_resets_releases_and_remaps() {
    let (sim, mut lpss) = world(ModelConfig::i2c());
    assert!(!sim.with_device(|d, _| d.function_running()));
    bring_up(&sim, &mut lpss);
    assert!(sim.with_device(|d, _| d.function_running()));
    assert_eq!(sim.with_device(|d, _| d.remap_addr()), BAR);
    let t = sim.trace();
    // Reset asserted, then function and iDMA released; remap low then high.
    let resets: Vec<u64> = writes(&t, p(LPSS_PRIV_RESETS.offset))
        .iter()
        .map(|w| w.1)
        .collect();
    assert_eq!(resets, [0, 0x7]);
    let lo = find_write(&t, p(LPSS_PRIV_REMAP_ADDR.offset), |_| true).unwrap();
    let hi = find_write(&t, p(LPSS_PRIV_REMAP_ADDR_HI.offset), |_| true).unwrap();
    assert!(lo < hi);
    // No SSP glue on an I2C function; no clock touched.
    assert_eq!(count_writes(&t, p(LPSS_PRIV_SSP_REG.offset)), 0);
    assert_eq!(count_writes(&t, p(LPSS_PRIV_CLOCK_PARAMS.offset)), 0);
    assert_eq!(lpss.state(), State::Up);
    assert!(
        sim.events().iter().any(|e| e.contains("New -> Up")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn spi_with_idma_reenables_multiblock_dma() {
    let (sim, mut lpss) = world(ModelConfig::spi());
    bring_up(&sim, &mut lpss);
    assert_eq!(sim.with_device(|d, _| d.reg(LPSS_PRIV_SSP_REG.offset)), 1);
    let (sim, mut lpss) = world(ModelConfig {
        no_idma: true,
        ..ModelConfig::spi()
    });
    bring_up(&sim, &mut lpss);
    assert_eq!(count_writes(&sim.trace(), p(LPSS_PRIV_SSP_REG.offset)), 0);
}

#[test]
fn init_pci_sets_bus_master_and_mwi() {
    let (_, lpss) = world(ModelConfig::i2c());
    let pci = sim::pci::ConfigBytes::new();
    pci.write16(hw::pci::PCI_COMMAND, 0x0002);
    assert_eq!(lpss.init_pci(&pci), 0x0016);
    assert_eq!(pci.read16(hw::pci::PCI_COMMAND), 0x0016);
}

#[test]
fn uart_clock_divider() {
    let (sim, mut lpss) = world(ModelConfig::uart());
    bring_up(&sim, &mut lpss);
    // 115200 baud x 16 from 100 MHz.
    let rate = lpss.set_clock_rate(1_843_200).unwrap();
    assert_eq!(rate, 1_843_200);
    assert_eq!(lpss.clock_rate().unwrap(), 0, "gated until enabled");
    lpss.enable_clock().unwrap();
    assert_eq!(lpss.clock_rate().unwrap(), 1_843_200);
    assert_eq!(sim.with_device(|d, _| d.clock_hz()), 1_843_200);
    // A change on a running clock is latched.
    assert_eq!(lpss.set_clock_rate(3_686_400).unwrap(), 3_686_400);
    assert_eq!(sim.with_device(|d, _| d.clock_hz()), 3_686_400);
    lpss.disable_clock().unwrap();
    assert_eq!(sim.with_device(|d, _| d.clock_hz()), 0);
    assert_eq!(
        lpss.set_clock_rate(0),
        Err(Error::Invalid(intel_lpss::Invalid::ClockRate))
    );
}

#[test]
fn the_i2c_clock_has_no_divider() {
    let (sim, mut lpss) = world(ModelConfig::i2c());
    bring_up(&sim, &mut lpss);
    assert_eq!(
        lpss.set_clock_rate(1_000_000),
        Err(Error::Unsupported(Unsupported::NoDivider))
    );
    assert_eq!(lpss.clock_rate().unwrap(), 133_000_000);
}

#[test]
fn divider_unity_quirk_on_the_dell_xps_9530() {
    let key = PciKey::new(PciId::new(0x8086, 0x51fb)).with_subsystem(PciId::new(0x1028, 0x0beb));
    let config = Config::for_pci(key, BAR).unwrap();
    assert!(config.quirks.contains(Quirks::CLOCK_DIVIDER_UNITY));
    let mcfg = ModelConfig {
        clock_params: 0x1234_5678 & !(1 << 31),
        ..ModelConfig::spi()
    };
    let (sim, mut lpss) = world_with(mcfg, config);
    bring_up(&sim, &mut lpss);
    let v = sim.with_device(|d, _| d.reg(LPSS_PRIV_CLOCK_PARAMS.offset));
    assert_eq!((v >> 1) & 0x7fff, 1);
    assert_eq!((v >> 16) & 0x7fff, 1);
}

#[test]
fn latency_tolerance() {
    let (sim, mut lpss) = world(ModelConfig::i2c());
    bring_up(&sim, &mut lpss);
    assert!(lpss.set_latency_tolerance(Some(100)).unwrap());
    assert!(
        !lpss.set_latency_tolerance(Some(100)).unwrap(),
        "unchanged: no write"
    );
    let (a, i) = (
        sim.with_device(|d, _| d.reg(LPSS_PRIV_ACTIVELTR.offset)),
        sim.with_device(|d, _| d.reg(LPSS_PRIV_IDLELTR.offset)),
    );
    assert_eq!((a, i), (0x8864, 0x8864));
    assert!(lpss.set_latency_tolerance(None).unwrap());
    assert_eq!(
        sim.with_device(|d, _| d.reg(LPSS_PRIV_ACTIVELTR.offset)) & 0x8000,
        0
    );
}

#[test]
fn suspend_saves_and_resets_except_a_uart() {
    let (sim, mut lpss) = world(ModelConfig::spi());
    bring_up(&sim, &mut lpss);
    lpss.set_clock_rate(10_000_000).unwrap();
    lpss.set_latency_tolerance(Some(42)).unwrap();
    let ctx = lpss.suspend(&sim).unwrap();
    assert!(!sim.with_device(|d, _| d.function_running()));
    assert_eq!(lpss.state(), State::Suspended);
    // Firmware or power loss scribbles over the block.
    sim.with_device(|d, cx| {
        for off in (0..0xfc).step_by(4) {
            sim::Device::mmio_write(d, cx, LPSS_PRIV_OFFSET + off, sim::Width::W32, 0);
        }
    });
    lpss.resume(&sim, &ctx);
    assert!(sim.with_device(|d, _| d.function_running()));
    assert_eq!(
        sim.with_device(|d, _| d.reg(LPSS_PRIV_ACTIVELTR.offset)) & 0x3ff,
        42
    );
    assert_eq!(sim.with_device(|d, _| d.remap_addr()), BAR);
    // A UART stays out of reset across suspend.
    let (sim, mut lpss) = world(ModelConfig::uart());
    bring_up(&sim, &mut lpss);
    lpss.suspend(&sim).unwrap();
    assert!(sim.with_device(|d, _| d.function_running()));
}

#[test]
fn acpi_rows() {
    let c = Config::for_acpi("INT34B8", 0xfe02_0000).unwrap();
    assert_eq!(c.info.clk_con_id, Some("baudclk"));
    assert!(Config::for_acpi("PNP0C09", 0).is_none());
}

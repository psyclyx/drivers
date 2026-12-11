//! Faults: a cell that is not there, a page that is not a PL011, the ZTE
//! layout, a transmitter that never drains.

mod common;

use common::*;
use hw::AmbaId;
use pl011::{Config, Error, Port, Unsupported, Wait};
use pl011_model::{Fault, ModelConfig, Pl011Model, Variant};
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn vanished_cell_is_gone() {
    let sim = Sim::new(Pl011Model::new(ModelConfig::default()), DMA_BASE);
    let cfg = Config::for_amba_regs(&sim.mmio(), UARTCLK).unwrap();
    sim.with_device(|m, _| m.vanish());
    // All ones in the id registers is a departed cell, not "not a PL011".
    assert_eq!(
        Config::for_amba_regs(&sim.mmio(), UARTCLK),
        Err(Error::Gone)
    );
    assert!(matches!(Port::new(sim.mmio(), cfg), Err(Error::Gone)));
}

#[test]
fn not_a_pl011_and_zte() {
    let sim = Sim::new(FlatRegs::new(0x1000), DMA_BASE);
    // Zero PCellID: answers, but no PrimeCell.
    assert_eq!(
        Config::for_amba_regs(&sim.mmio(), UARTCLK).err(),
        Some(Error::Unsupported(Unsupported::NotPl011))
    );
    assert_eq!(
        Config::for_amba_checked(AmbaId(0x0004_1031), UARTCLK).err(),
        Some(Error::Unsupported(Unsupported::NotPl011))
    );
    assert_eq!(
        Config::for_amba_checked(AmbaId(0x0008_c011), UARTCLK).err(),
        Some(Error::Unsupported(Unsupported::ZteLayout))
    );
    assert!(Config::for_amba_checked(AmbaId(0x0014_1011), UARTCLK).is_ok());
}

#[test]
fn stuck_transmitter_times_out_the_flush() {
    let (sim, mut port) = world(Variant::Arm { rev: 1 });
    bring_up(&mut port);
    sim.with_device(|m, _| m.inject(Fault::TxStuck));
    assert!(port.put(b'x'));
    let t0 = sim.now();
    let r = sim.run(port.flush(&sim));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::TxDrain,
            ..
        })
    ));
    assert_eq!(sim.now().since(t0), fast().tx_drain.limit);
    // Gone mid-wait: reported as such, not as a timeout.
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(port.flush(&sim)), Err(Error::Gone));
}

#[test]
fn a_departed_cell_raises_no_interrupt_and_receives_nothing() {
    // Fault-sweep finding: MIS reading all ones claimed every interrupt,
    // so a handler drained and acknowledged a missing cell on every pass
    // (and returned IRQ_HANDLED for a shared line that was not its own).
    let (sim, mut port) = world(Variant::Arm { rev: 1 });
    bring_up(&mut port);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(port.take_irq(), pl011::IrqEvents::default());
    assert_eq!(port.irq_handle().take_irq(), pl011::IrqEvents::default());
    assert_eq!(port.get(), None);
    assert!(!port.put(b'x'));
}

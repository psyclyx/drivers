//! The driver, the model and the simulator compiled to WebAssembly: bring
//! a UART up, print a line through it at 115200 baud under virtual time,
//! receive an echo, drain with the bounded flush.
//!
//! ```text
//! cargo build -p halos-pl011-model --example pl011_wasm_demo --target wasm32-wasip1
//! wasmtime target/wasm32-wasip1/debug/examples/pl011_wasm_demo.wasm
//! ```

use hw::Mmio;
use pl011::{Config, LineControl, Port};
use pl011_model::{ModelConfig, Pl011Model};
use sim::{DMA_BASE, Sim};

fn main() {
    let sim = Sim::new(Pl011Model::new(ModelConfig::default()), DMA_BASE);
    sim.set_tracing(false);
    let cfg = Config::for_amba_checked(
        hw::AmbaId::identify(&sim.mmio()).expect("a PrimeCell"),
        24_000_000,
    )
    .expect("a PL011");
    let mut port = Port::new(sim.mmio(), cfg).expect("attach");
    println!(
        "PL011 id {:#010x} rev {}: FIFO {} deep, uartclk {} Hz",
        cfg.id.0,
        cfg.id.revision(),
        port.fifosize(),
        cfg.uartclk
    );
    port.startup();
    let baud = port
        .set_line(115_200, LineControl::N8_1, false)
        .expect("115200");
    println!(
        "line: 8N1 at {baud} baud (IBRD {}, FBRD {})",
        port.regs().read32(0x24),
        port.regs().read32(0x28)
    );

    let msg = b"hello from a pure driver\n";
    let t0 = sim.now();
    for &b in msg {
        while !port.put(b) {
            // FIFO full: let the simulated transmitter shift a character.
            sim.advance(core::time::Duration::from_micros(90));
        }
    }
    sim.run(port.flush(&sim)).expect("drained");
    let sent = sim.with_device(|m, _| m.take_transmitted());
    println!(
        "sent {} bytes in {:?} virtual ({:.0} baud effective): {:?}",
        sent.len(),
        sim.now().since(t0),
        f64::from(u32::try_from(sent.len()).unwrap()) * 10.0 / sim.now().since(t0).as_secs_f64(),
        String::from_utf8_lossy(&sent)
    );
    assert_eq!(sent, msg);

    sim.with_device(|m, _| m.inject_rx(b"echo!"));
    let ev = port.take_irq();
    let mut got = Vec::new();
    while let Some(b) = port.get() {
        got.push(b.data);
    }
    println!(
        "irq: rx={} tx={} status {:#x}; received {:?}",
        ev.rx,
        ev.tx,
        ev.status.0,
        String::from_utf8_lossy(&got)
    );
    assert_eq!(got, b"echo!");
    port.shutdown();
    println!("shut down; interrupt mask {:#x}", port.irq_mask().0);
}

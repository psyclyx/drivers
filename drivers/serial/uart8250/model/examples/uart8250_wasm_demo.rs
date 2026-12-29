//! The whole stack with no operating system underneath: `halos-uart8250`
//! driving the UART model through `halos-sim`, built for `wasm32-wasip1`
//! and run under wasmtime (or natively; it is ordinary Rust).
//!
//!     cargo build -p halos-uart8250-model --example uart8250_wasm_demo --target wasm32-wasip1
//!     wasmtime target/wasm32-wasip1/debug/examples/uart8250_wasm_demo.wasm

use core::time::Duration;

use sim::{BusAddr, Instant, Sim};
use uart8250::ctrl::{Config, Controller};
use uart8250::wire::{LineSettings, Mctrl};
use uart8250_model::{ModelConfig, Uart8250Model};

fn main() {
    let sim = Sim::new(Uart8250Model::new(ModelConfig::default()), BusAddr(0));
    sim.set_tracing(false);
    let mut uart = Controller::new(sim.mmio(), Config::pc_com()).expect("attach");
    let t = sim
        .run(uart.autoconfig(&sim))
        .expect("autoconfig")
        .port_type;
    println!(
        "detected {} ({:?}): fifo {} bytes, tx_loadsz {}, caps {:?}",
        t.name(),
        t,
        uart.detected().fifo_size,
        uart.detected().tx_loadsz,
        uart.detected().caps
    );
    sim.run(uart.startup(&sim)).expect("startup");
    let div = uart
        .configure(LineSettings::EIGHT_N1, 115_200, false)
        .expect("configure");
    println!(
        "115200 8N1: divisor {} -> {} baud, LCR {:#04x}, FCR {:#04x}, bugs {:?}",
        div.quot,
        div.actual,
        uart.lcr().0,
        uart.fcr().0,
        uart.detected().bugs
    );
    uart.set_mctrl(Mctrl {
        dtr: true,
        rts: true,
        loopback: true,
        ..Mctrl::NONE
    });
    let msg = b"pure drivers";
    let mut sent = 0;
    let mut got = Vec::new();
    while got.len() < msg.len() {
        if sent < msg.len() {
            sent += uart.write_fifo(&msg[sent..]);
        }
        while let Some((b, _)) = uart.read_byte() {
            got.push(b);
        }
        sim.advance(Duration::from_micros(50));
    }
    println!(
        "loopback: {:?} after {:?} virtual, MSR {:?}",
        core::str::from_utf8(&got).unwrap(),
        sim.now().since(Instant::ZERO),
        uart.modem_status()
    );
    assert_eq!(&got[..], msg);
    uart.shutdown(&sim);
    println!("shut down; IER {:#04x}", uart.ier().0);
}

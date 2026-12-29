//! The 16550A through `halos-uart8250` against QEMU's `isa-serial` at COM2
//! (`0x2f8`, `-serial null`), polled. COM1 is the harness console and is
//! not touched.
//!
//! The crate's "wiring it into a kernel" sequence: `autoconfig()` (type
//! detection, FIFO probe), `serial8250_do_startup()`, `set_termios` at
//! 115200 8N1, then the modem-control loopback (`UART_MCR_LOOP`): every
//! byte written comes back on the receiver and the modem outputs come back
//! on the status inputs, which is the only way to see data move on a port
//! whose backend is `null`.

use core::time::Duration;

use halos::pure::drivers::hw::{PortWindow, hal::block_on};
use halos::pure::drivers::uart8250::wire::{LineSettings, Mctrl, RxFlag};
use halos::pure::drivers::uart8250::{Config, Controller, PortType};

use crate::ctx::Ctx;
use crate::runner::{Failure, Result};
use crate::{ensure, println};

/// COM2.
const COM2: u16 = 0x2f8;
/// Bytes sent through the loopback: more than the 16-byte FIFO, so the
/// transmitter has to drain while we read.
const PATTERN_LEN: usize = 40;
/// How long one byte may take to come back (a frame at 115200 is 87 µs).
const RX_WAIT: Duration = Duration::from_millis(50);

fn err(what: &str, e: impl core::fmt::Display) -> Failure {
    Failure::new(false, format_args!("{what}: {e}"))
}

/// Autoconfig finds a 16550A, startup/configure program it, and a loopback
/// round trip returns every byte and every modem line.
pub fn loopback_roundtrip(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    let mut uart = Controller::new(
        PortWindow::new(ctx.ports_for("uart8250"), COM2),
        Config::pc_com(),
    )
    .map_err(|e| err("attach", e))?;
    let found = block_on(uart.autoconfig(hal), || {}).map_err(|e| err("autoconfig", e))?;
    let kind = found.port_type;
    println!(
        "  COM2 {COM2:#x}: {kind:?}, caps {:?}, bugs {:?}, fifo {} B, tx_loadsz {}",
        found.caps, found.bugs, found.fifo_size, found.tx_loadsz
    );
    ensure!(
        kind == PortType::Port16550A,
        "QEMU's serial is a 16550A, found {kind:?}"
    );
    ensure!(found.fifo_size == 16, "fifo size {}", found.fifo_size);

    let found = block_on(uart.startup(hal), || {}).map_err(|e| err("startup", e))?;
    println!("  startup observed bugs {:?}", found.bugs);
    let div = uart
        .configure(LineSettings::EIGHT_N1, 115_200, false)
        .map_err(|e| err("configure", e))?;
    println!(
        "  started; divisor {} ({} baud), LCR {:?}, FCR {:?}, read back divisor {}",
        div.quot,
        div.actual,
        uart.lcr(),
        uart.fcr(),
        uart.read_divisor()
    );
    ensure!(
        div.quot == 1 && uart.read_divisor() == 1,
        "115200 is divisor 1"
    );

    // Loopback with DTR and OUT1 raised, RTS and OUT2 low: the inputs
    // follow (DSR, RI) and the others stay low (16550 datasheet, MCR bit 4).
    uart.set_mctrl(Mctrl {
        dtr: true,
        out1: true,
        loopback: true,
        ..Mctrl::NONE
    });
    let ms = uart.get_mctrl();
    println!("  loopback modem status {ms:?}");
    ensure!(ms.dsr && ms.ri && !ms.cts && !ms.dcd, "loopback MSR {ms:?}");

    // Drain anything left over, then the data round trip.
    while uart.read_byte().is_some() {}
    let t0 = crate::clock::now_ns();
    for i in 0..PATTERN_LEN {
        let sent = (i as u8).wrapping_mul(37) ^ 0x5a;
        block_on(uart.write_byte_blocking(hal, sent), || {}).map_err(|e| err("write", e))?;
        let (got, st) =
            block_on(uart.read_byte_blocking(hal, RX_WAIT), || {}).map_err(|e| err("read", e))?;
        ensure!(
            got == sent && st.flag == RxFlag::Normal && !st.overrun,
            "byte {i}: sent {sent:#04x}, got {got:#04x} {st:?}"
        );
    }
    let us = (crate::clock::now_ns() - t0) / 1000;
    println!("  {PATTERN_LEN} bytes looped back in {us} µs");

    uart.set_mctrl(Mctrl::NONE);
    uart.shutdown(hal);
    ensure!(!uart.is_started(), "still started after shutdown");
    println!("  shut down; IER {:?}, MCR {:?}", uart.ier(), uart.mcr());
    Ok(())
}

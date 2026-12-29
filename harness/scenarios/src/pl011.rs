//! The PL011 through `halos-pl011`, on QEMU virt's second UART
//! (`pl011@9040000`, present when QEMU is given two `-serial` options;
//! the first one is the console and stays the harness's).
//!
//! * `pl011_loopback`: identify the cell, `pl011_startup`, 115200 8N1 from
//!   the 24 MHz `apb_pclk`, internal loopback (`CR.LBE`), send a pattern
//!   longer than the FIFO, read every byte back error-free, drain, shut
//!   down.

use core::time::Duration;
use halos::pure::drivers::pl011;

use halos::pure::drivers::hw::hal::block_on;
use halos::pure::drivers::pl011::{AmbaId, Config, LineControl, Mctrl, Port};

use crate::ctx::Ctx;
use crate::mmio::map;
use crate::runner::Result;
use crate::{ensure, fail, println, skip};

/// `VIRT_UART1` (QEMU `hw/arm/virt.c`).
const BASE: usize = 0x0904_0000;
/// `apb-pclk` on `-M virt`.
const UARTCLK: u32 = 24_000_000;

/// Loop bytes through the UART.
pub fn loopback(ctx: &mut Ctx) -> Result {
    // SAFETY: the second PL011's 4 KiB page on `-M virt`; with one
    // `-serial` nothing is mapped there and reads return zero, which the
    // PrimeCell id check below rejects. Nothing else in the harness
    // touches it.
    let regs = unsafe { map("pl011", BASE as *mut u8, 0x1000) };
    let id = AmbaId::identify(&regs).map_err(pl011::Error::from);
    let cfg = match id.and_then(|id| Config::for_amba_checked(id, UARTCLK)) {
        Ok(c) => c,
        Err(e) => skip!("no second PL011 at {BASE:#x} (QEMU needs a second -serial): {e}"),
    };
    let mut port = match Port::new(regs, cfg) {
        Ok(p) => p,
        Err(e) => fail!("attach: {e}"),
    };
    port.startup();
    let baud = match port.set_line(115_200, LineControl::N8_1, false) {
        Ok(b) => b,
        Err(e) => fail!("set_line: {e}"),
    };
    println!(
        "  PL011 id {:#010x}, FIFO {} deep, {baud} baud",
        cfg.id.0,
        port.fifosize()
    );
    port.set_mctrl(Mctrl {
        dtr: true,
        rts: true,
        loopback: true,
        ..Mctrl::default()
    });
    let msg: [u8; 64] = core::array::from_fn(|i| (i as u8).wrapping_mul(37).wrapping_add(1));
    let mut got = [0u8; 64];
    let (mut sent, mut recvd) = (0, 0);
    let deadline = ctx.hal.now() + Duration::from_millis(500);
    while recvd < msg.len() {
        if sent < msg.len() && port.put(msg[sent]) {
            sent += 1;
        }
        while let Some(b) = port.get() {
            ensure!(!b.has_error(), "receive error on byte {recvd}: {b:?}");
            if recvd < got.len() {
                got[recvd] = b.data;
            }
            recvd += 1;
        }
        if ctx.hal.now() > deadline {
            fail!("looped back {recvd} of {} bytes (sent {sent})", msg.len());
        }
    }
    ensure!(got == msg, "bytes differ: {:02x?}", &got[..8]);
    if let Err(e) = block_on(port.flush(&ctx.hal), || {}) {
        fail!("flush: {e}");
    }
    port.set_mctrl(Mctrl::default());
    port.shutdown();
    println!("  {recvd} bytes looped back");
    Ok(())
}

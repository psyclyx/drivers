//! Console: the 8250/16550 UART at COM1 (`0x3f8`), polled transmit only.
//!
//! The register block is a [`PortWindow`] over [`X86PortIo`], so even the
//! console goes through the `Mmio` trait the drivers use. Register names
//! and bits are `UART_*` from `include/uapi/linux/serial_reg.h`. A later
//! wave swaps this file's register code for `pure-uart8250`.

use core::fmt;

use hal_baremetal::X86PortIo;
use pure_hw::{Mmio, PortWindow, Reg};

/// COM1.
pub const BASE: u16 = 0x3f8;

/// Transmit holding register (DLAB = 0).
const THR: Reg<u8> = Reg::new(0);
/// Divisor latch low (DLAB = 1).
const DLL: Reg<u8> = Reg::new(0);
/// Interrupt enable (DLAB = 0).
const IER: Reg<u8> = Reg::new(1);
/// Divisor latch high (DLAB = 1).
const DLM: Reg<u8> = Reg::new(1);
/// FIFO control.
const FCR: Reg<u8> = Reg::new(2);
/// Line control.
const LCR: Reg<u8> = Reg::new(3);
/// Modem control.
const MCR: Reg<u8> = Reg::new(4);
/// Line status.
const LSR: Reg<u8> = Reg::new(5);

/// `UART_LCR_WLEN8`.
const LCR_8N1: u8 = 0x03;
/// `UART_LCR_DLAB`.
const LCR_DLAB: u8 = 0x80;
/// `UART_FCR_ENABLE_FIFO | CLEAR_RCVR | CLEAR_XMIT | TRIGGER_14`.
const FCR_ENABLE_CLEAR: u8 = 0xc7;
/// `UART_MCR_DTR | UART_MCR_RTS | UART_MCR_OUT2`.
const MCR_DTR_RTS_OUT2: u8 = 0x0b;
/// `UART_LSR_THRE`.
const LSR_THRE: u8 = 0x20;
/// `UART_LSR_TEMT`.
const LSR_TEMT: u8 = 0x40;

/// The console UART.
pub struct Uart {
    regs: PortWindow<X86PortIo>,
}

/// The console.
pub static UART: Uart = Uart {
    // SAFETY: ring 0; COM1's eight ports belong to this value alone.
    regs: PortWindow::new(unsafe { X86PortIo::new() }, BASE),
};

impl Uart {
    /// Program 115200 8N1 with FIFOs, interrupts off. QEMU's model
    /// transmits regardless of the divisor; a real UART would not.
    pub fn init(&self) {
        let r = &self.regs;
        r.write(IER, 0);
        r.write(LCR, LCR_DLAB);
        r.write(DLL, 1); // 1.8432 MHz / 16 / 115200
        r.write(DLM, 0);
        r.write(LCR, LCR_8N1);
        r.write(FCR, FCR_ENABLE_CLEAR);
        r.write(MCR, MCR_DTR_RTS_OUT2);
    }

    /// Transmit one byte, waiting for the holding register to empty.
    pub fn put(&self, byte: u8) {
        while self.regs.read(LSR) & LSR_THRE == 0 {
            core::hint::spin_loop();
        }
        self.regs.write(THR, byte);
    }

    /// Wait until the transmitter is completely empty.
    pub fn flush(&self) {
        while self.regs.read(LSR) & LSR_TEMT == 0 {
            core::hint::spin_loop();
        }
    }
}

/// A zero-size [`fmt::Write`] over the console that turns `\n` into `\r\n`.
pub struct Console;

impl fmt::Write for Console {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        for b in s.bytes() {
            if b == b'\n' {
                UART.put(b'\r');
            }
            UART.put(b);
        }
        Ok(())
    }
}

/// Print to the console.
#[macro_export]
macro_rules! print {
    ($($arg:tt)*) => {{
        let _ = ::core::fmt::Write::write_fmt(&mut $crate::uart::Console, format_args!($($arg)*));
    }};
}

/// Print a line to the console.
#[macro_export]
macro_rules! println {
    () => { $crate::print!("\n") };
    ($($arg:tt)*) => {{
        $crate::print!($($arg)*);
        $crate::print!("\n");
    }};
}

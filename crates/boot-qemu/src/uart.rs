//! PL011 UART at the `virt` machine's fixed address, polled transmit only.
//!
//! The register region is a [`VolatileMmio`], so even the console goes
//! through the same trait the drivers use.

use core::fmt;

use hal_baremetal::VolatileMmio;
use pure_hw::{Mmio, Reg};

/// Physical address of the PL011 on `-M virt` (QEMU `hw/arm/virt.c`, `VIRT_UART`).
pub const BASE: usize = 0x0900_0000;
const LEN: usize = 0x1000;

/// Data register.
const DR: Reg<u32> = Reg::new(0x000);
/// Flag register.
const FR: Reg<u32> = Reg::new(0x018);
/// Integer baud rate divisor.
const IBRD: Reg<u32> = Reg::new(0x024);
/// Fractional baud rate divisor.
const FBRD: Reg<u32> = Reg::new(0x028);
/// Line control.
const LCR_H: Reg<u32> = Reg::new(0x02c);
/// Control.
const CR: Reg<u32> = Reg::new(0x030);
/// Interrupt mask set/clear.
const IMSC: Reg<u32> = Reg::new(0x038);
/// Interrupt clear.
const ICR: Reg<u32> = Reg::new(0x044);

/// FR: transmit FIFO full.
const FR_TXFF: u32 = 1 << 5;
/// FR: UART busy transmitting.
const FR_BUSY: u32 = 1 << 3;
/// LCR_H: 8 data bits, FIFOs enabled.
const LCR_H_8N1_FIFO: u32 = (0b11 << 5) | (1 << 4);
/// CR: UART enable, transmit enable, receive enable.
const CR_ENABLE_TX_RX: u32 = 1 | (1 << 8) | (1 << 9);

/// The console UART.
pub struct Uart {
    regs: VolatileMmio,
}

// SAFETY: every access is a volatile MMIO load or store to a device whose
// registers are designed for concurrent access; the only shared CPU state is
// the register pointer, which is immutable.
unsafe impl Sync for Uart {}

/// The console.
pub static UART: Uart = Uart {
    // SAFETY: the PL011 is at this address on every `-M virt`, the region is
    // 4 KiB of device memory, and nothing else in this binary touches it.
    regs: unsafe { VolatileMmio::new(BASE as *mut u8, LEN) },
};

impl Uart {
    /// Program 8N1 with FIFOs and enable the transmitter. QEMU's model
    /// transmits regardless, but a real PL011 would not.
    pub fn init(&self) {
        let r = &self.regs;
        r.write(CR, 0);
        r.write(ICR, 0x7ff);
        r.write(IMSC, 0);
        // 24 MHz reference clock / (16 * 115200) = 13.02: IBRD 13, FBRD 1.
        r.write(IBRD, 13);
        r.write(FBRD, 1);
        r.write(LCR_H, LCR_H_8N1_FIFO);
        r.write(CR, CR_ENABLE_TX_RX);
    }

    /// Transmit one byte, waiting for FIFO space.
    pub fn put(&self, byte: u8) {
        while self.regs.read(FR) & FR_TXFF != 0 {
            core::hint::spin_loop();
        }
        self.regs.write(DR, u32::from(byte));
    }

    /// Wait until the transmit FIFO has drained.
    pub fn flush(&self) {
        while self.regs.read(FR) & FR_BUSY != 0 {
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

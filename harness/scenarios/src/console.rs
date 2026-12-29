//! The console: a polled-transmit UART behind [`print!`](crate::print) and
//! [`println!`](crate::println), driven through the workspace's own UART
//! drivers' register maps and helpers.
//!
//! * aarch64 `virt`: the PL011 at `0x0900_0000` (`VIRT_UART`) through
//!   `halos-pl011` (`pl011::io::put`, `pl011::io::tx_empty`).
//! * x86 q35: the 8250 at COM1 (`0x3f8`) through `halos-uart8250`'s
//!   [`Regs`](halos::pure::drivers::uart8250::Regs) over a `PortWindow`.
//!
//! The console is a `static` used from the panic and exception handlers, so
//! it holds no driver state and every method takes `&self`; it does not
//! use the drivers' `Controller`/`Port`, which own mutable state.

use core::fmt;

pub use arch::{BASE, UART};

#[cfg(target_arch = "aarch64")]
mod arch {
    use hal_baremetal::VolatileMmio;
    use halos::pure::drivers::hw::Mmio;
    use halos::pure::drivers::pl011;
    use halos::pure::drivers::pl011::regs::{CR, Cr, FBRD, Fr, IBRD, ICR, IMSC, LCRH, LcrH};
    use halos::pure::drivers::pl011::{Irq, io};

    /// Physical address of the PL011 on `-M virt` (QEMU `hw/arm/virt.c`, `VIRT_UART`).
    pub const BASE: usize = 0x0900_0000;

    /// The console UART.
    pub struct Uart {
        regs: VolatileMmio,
    }

    /// The console.
    pub static UART: Uart = Uart {
        // SAFETY: the PL011 is at this address on every `-M virt`, the
        // region is 4 KiB of device memory, and nothing else in this binary
        // touches it (the `pl011_loopback` scenario drives the second UART).
        regs: unsafe { VolatileMmio::new(BASE as *mut u8, pl011::regs::SIZE) },
    };

    impl Uart {
        /// Program 8N1 with FIFOs and enable the transmitter
        /// (`pl011_setup_port` order: disable, clear and mask interrupts,
        /// divisor, line control, enable). QEMU's model transmits
        /// regardless, but a real PL011 would not.
        pub fn init(&self) {
            let r = &self.regs;
            r.write(CR, Cr(0));
            r.write(ICR, Irq::ALL);
            r.write(IMSC, Irq(0));
            // 24 MHz reference clock / (16 * 115200) = 13.02: IBRD 13, FBRD 1.
            r.write(IBRD, 13);
            r.write(FBRD, 1);
            r.write(LCRH, LcrH(0).with(LcrH::WLEN, 0b11).with(LcrH::FEN, 1));
            r.write(
                CR,
                Cr(0).with(Cr::UARTEN, 1).with(Cr::TXE, 1).with(Cr::RXE, 1),
            );
        }

        /// Transmit one byte, waiting for FIFO space.
        pub fn put(&self, byte: u8) {
            while !io::put(&self.regs, byte) {
                core::hint::spin_loop();
            }
        }

        /// Wait until the transmit FIFO and shift register have drained.
        pub fn flush(&self) {
            while !io::tx_empty(&self.regs, Fr::BUSY.mask()) {
                core::hint::spin_loop();
            }
        }
    }

    // SAFETY: every access is a volatile MMIO load or store to a device
    // whose registers are designed for concurrent access; the only shared
    // CPU state is the register pointer, which is immutable.
    unsafe impl Sync for Uart {}
}

#[cfg(target_arch = "x86_64")]
mod arch {
    use hal_baremetal::X86PortIo;
    use halos::pure::drivers::hw::PortWindow;
    use halos::pure::drivers::uart8250::regs::{
        Fcr, Lcr, Lsr, Mcr, UART_FCR, UART_IER, UART_LCR, UART_LSR, UART_MCR, UART_TX,
    };
    use halos::pure::drivers::uart8250::{AccessWidth, Regs};

    /// COM1.
    pub const BASE: u16 = 0x3f8;

    /// The console UART.
    pub struct Uart {
        regs: Regs<PortWindow<X86PortIo>>,
    }

    /// The console.
    pub static UART: Uart = Uart {
        // SAFETY: ring 0; COM1's eight ports belong to this value alone
        // (the `uart8250_loopback_roundtrip` scenario drives COM2).
        regs: Regs::new(
            PortWindow::new(unsafe { X86PortIo::new() }, BASE),
            0,
            AccessWidth::Byte,
        ),
    };

    impl Uart {
        /// Program 115200 8N1 with FIFOs, interrupts off. QEMU's model
        /// transmits regardless of the divisor; a real UART would not.
        pub fn init(&self) {
            let r = &self.regs;
            r.write(UART_IER, 0);
            r.write(UART_LCR, Lcr::DLAB_BIT);
            r.dl_write(1); // 1.8432 MHz / 16 / 115200
            r.write(UART_LCR, Lcr::WLEN8);
            r.write(
                UART_FCR,
                Fcr(0)
                    .with(Fcr::ENABLE_FIFO, 1)
                    .with(Fcr::CLEAR_RCVR, 1)
                    .with(Fcr::CLEAR_XMIT, 1)
                    .with(Fcr::R_TRIG, 0b11)
                    .0,
            );
            r.write(
                UART_MCR,
                Mcr(0)
                    .with(Mcr::DTR, 1)
                    .with(Mcr::RTS, 1)
                    .with(Mcr::OUT2, 1)
                    .0,
            );
        }

        /// Transmit one byte, waiting for the holding register to empty.
        pub fn put(&self, byte: u8) {
            while !Lsr(self.regs.read(UART_LSR)).is_set(Lsr::THRE) {
                core::hint::spin_loop();
            }
            self.regs.write(UART_TX, byte);
        }

        /// Wait until the transmitter is completely empty.
        pub fn flush(&self) {
            while !Lsr(self.regs.read(UART_LSR)).tx_empty() {
                core::hint::spin_loop();
            }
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
        let _ = ::core::fmt::Write::write_fmt(&mut $crate::console::Console, format_args!($($arg)*));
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

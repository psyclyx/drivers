//! Everything that can go wrong, as data.
//!
//! `Error::Gone` is a status register reading all ones: nothing answers at
//! this address (`serial8250_do_startup`: "LSR safety check engaged!",
//! `-ENODEV`).

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `LSR.THRE` (and `TEMT` when asked) to set
        /// (`serial8250_wait_for_xmitr` / `wait_for_lsr`).
        TxEmpty => "LSR.THRE/TEMT (transmitter empty)",
        /// `MSR.CTS` to assert before a flow-controlled transmit
        /// (`serial8250_wait_for_xmitr`'s 1 s flow-control wait).
        Cts => "MSR.CTS (flow control)",
        /// `LSR.DR` for a byte to arrive (`serial8250_get_poll_char`).
        RxReady => "LSR.DR (a received byte)",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// The baud rate is outside what the clock and the 16-bit divisor
        /// can produce (`serial8250_get_baud_rate`'s `min..=max`, 1 %
        /// tolerance included in `max`).
        Baud { baud: u32, min: u32, max: u32 } => "baud {baud} outside {min}..={max}",
        /// A register index above `UART_SCR`.
        Register(u8) => "register {} beyond UART_SCR",
        /// A `regshift` above 7 (register 7 would leave a 1 KiB window), or
        /// below the access width's [`AccessWidth::min_regshift`](crate::AccessWidth::min_regshift)
        /// (word or dword accesses that would be unaligned and overlap).
        RegShift(u8) => "regshift {} out of range for the access width",
        /// A clock of zero.
        Clock => "uartclk is zero",
    }
    /// What this driver does not implement or the device does not offer.
    pub enum Unsupported {
        /// `autoconfig` found no UART: the `IER` test failed
        /// ("We failed; there's nothing here").
        NoPort => "no UART here (IER test failed)",
        /// `autoconfig` found no UART: the loopback test failed
        /// (`MSR` did not follow `MCR` with `LOOP` set).
        NoLoopback => "no UART here (loopback test failed)",
        /// `autoconfig` saw an `IIR` FIFO code of `0x40`, which no known
        /// chip produces (`PORT_UNKNOWN`).
        UnknownPort => "unknown port type (IIR FIFO code 0x40)",
        /// The port type has no FIFO, and the operation needs one.
        NoFifo => "port has no FIFO",
    }
}

//! What can go wrong, as data. A cell whose `FR` reads all ones is
//! [`Error::Gone`].

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// The transmitter to drain (`FR.BUSY` clear; `pl011_console_write`'s
        /// unbounded `cpu_relax()` loop, `uart_wait_until_sent`).
        TxDrain => "the transmitter to drain (FR.BUSY clear)",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A baud rate the divisors cannot produce at this clock: zero, above
        /// `uartclk / 16` (`/ 8` with oversampling), or so low `IBRD` overflows.
        Baud { baud: u32, uartclk: u32 } => "baud {baud} not reachable from a {uartclk} Hz clock",
        /// A zero `uartclk` where the divisors need one.
        NoClock => "uartclk is zero",
    }
    /// What this driver does not implement or the part does not offer.
    pub enum Unsupported {
        /// The peripheral id is not in `pl011_ids[]`.
        NotPl011 => "peripheral id is not a PL011",
        /// The ZTE layout (`pl011_zte_offsets`), which moves every register.
        ZteLayout => "ZTE register layout",
        /// The line settings are fixed (SBSA `fixed_options`).
        FixedOptions => "line settings are fixed on this part",
        /// The UART may not be disabled (SBSA `always_enabled`).
        AlwaysEnabled => "this part cannot be disabled",
    }
}

/// A page that is not a PrimeCell is not a PL011 (`AmbaId::identify(&regs)?`).
impl hw::AmbaVocab for Vocab {
    const NOT_PRIME_CELL: Unsupported = Unsupported::NotPl011;
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::Timeout;
    use hw::wait::Waited;

    #[test]
    fn displays_and_wait_mapping() {
        let gone: Error = Waited::Gone {
            what: Wait::TxDrain,
        }
        .into();
        assert_eq!(gone, Error::Gone);
        let t = Timeout::new(core::time::Duration::from_millis(3));
        let e: Error = Waited::TimedOut {
            what: Wait::TxDrain,
            timeout: t,
        }
        .into();
        assert!(std::format!("{e}").contains("BUSY"));
        assert!(
            std::format!(
                "{}",
                Error::from(Invalid::Baud {
                    baud: 1,
                    uartclk: 2
                })
            )
            .contains("baud 1")
        );
        assert!(std::format!("{}", Error::from(Invalid::NoClock)).contains("zero"));
        for u in [
            Unsupported::NotPl011,
            Unsupported::ZteLayout,
            Unsupported::FixedOptions,
            Unsupported::AlwaysEnabled,
        ] {
            assert_ne!(std::format!("{}", Error::from(u)), "");
        }
    }
}

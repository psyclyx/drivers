//! Everything that can go wrong, as data.

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `arch/x86/kernel/i8253.c`: "Modern chipsets can disable the PIT
        /// clock which makes it unusable".
        Counting => "the latched count to change",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A tick rate whose `PIT_LATCH` does not fit the 16-bit counter
        /// (below 19 Hz) or is zero.
        Frequency(u32) => "tick rate {} Hz has no 16-bit latch",
        /// A one-shot delta outside the clockevent bounds Linux registers
        /// (`clockevents_config_and_register(.., 0xF, 0x7FFF)`).
        Delta(u16) => "one-shot delta {} outside 0xf..=0x7fff",
        /// A channel index above 2.
        Channel(u8) => "no channel {}",
    }
    /// What this driver does not do.
    pub enum Unsupported {
        /// BCD counting: Linux never uses it and the arithmetic here is binary.
        Bcd => "BCD counting",
        /// The read-back command on an 8253 (it has none).
        ReadBack => "read-back on an 8253",
    }
    // No `enum Fault`: the PIT reports nothing. `Error::Gone` is every
    // read answering all ones (an 8254 latches a real count; an empty
    // port reads `0xff`).
}

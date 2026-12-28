//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// A TCS register to hold the value written to it.
        Latch(usize) => "TCS register {:#x} to latch",
        /// A TCS free of other requests for the same resources.
        Free => "a free TCS",
        /// The accelerators to answer.
        Response(u8) => "TCS {} to complete",
        /// The dedicated TCS to finish its last request.
        FastPath => "the fast path TCS to go idle",
        /// The two command channels to settle.
        Channel => "the channels to settle",
        /// The new channel to take over.
        Switch => "the channel switch",
    }
    /// Request errors.
    pub enum Invalid {
        /// Not started.
        State => "controller not started",
        /// A request holds 1 to 16 commands, and a batch only full requests.
        Payload => "request length",
        /// Requests are outstanding.
        Busy => "requests are outstanding",
        /// The hardware runs the active state.
        Autonomous => "active request while the hardware is in control",
        /// The TCS groups exceed what the block has.
        Layout => "TCS layout",
        /// More resources than the caller made room for.
        Resources => "too many resources",
        /// Not a hardware channel controller, or already in that state.
        Channel => "channel state",
    }
    /// Missing capabilities.
    pub enum Unsupported {
        /// Drivers 3 and up need another configuration register.
        Drv(u8) => "DRV {}",
        /// The sleep or wake votes do not fit the TCSes.
        Slots => "sleep and wake votes exceed the TCSes",
        /// The block cannot run power states by itself.
        Solver => "solver mode",
        /// No TCS for this kind of request.
        Group => "no TCS for this request",
    }
}

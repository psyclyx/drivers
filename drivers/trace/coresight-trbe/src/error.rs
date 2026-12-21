//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Invalid trace buffer lifecycle.
        State => "Invalid trace buffer lifecycle",
        /// Misaligned page mapping or trace pointer.
        Alignment => "Misaligned page mapping or trace pointer",
        /// Trace window exceeds mapping or cannot hold a fill interval.
        Window => "Trace window exceeds mapping or cannot hold a fill interval",
        /// Virtual address or offset overflow.
        Overflow => "Virtual address or offset overflow",
        /// Read outside the frozen trace.
        Read => "Read outside the frozen trace",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// No accessible trace buffer extension.
        Extension => "No accessible trace buffer extension",
        /// Self-hosted source filtering unavailable.
        Filter => "Self-hosted source filtering unavailable",
        /// Buffer controlled by a higher exception level.
        Owned => "Buffer controlled by a higher exception level",
        /// Trace buffer disabled by CPU erratum.
        Broken => "Trace buffer disabled by CPU erratum",
        /// Trace write alignment exceeds 2048 bytes.
        Alignment => "Trace write alignment exceeds 2048 bytes",
    }
    /// Device faults.
    pub enum Fault {
        /// Sink or CPU filter already in use.
        Busy => "Sink or CPU filter already in use",
        /// CPU register transport.
        Bus(hw::Kind) => "CPU register {:?}",
        /// CPU register did not retain programmed fields.
        Write(u16) => "register {:#x} changed",
        /// Active CPU or buffer mapping changed.
        Changed => "Active CPU or buffer mapping changed",
        /// Hardware write pointer outside the granted interval.
        Pointer => "Hardware write pointer outside the granted interval",
        /// Trace aborted or unexpected trigger.
        Abort(u64) => "trace status {:#x}",
    }
}

pub(crate) fn bus(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}

//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Wrong power state or unfinished clock transaction.
        State => "Wrong power state or unfinished clock transaction",
        /// Scenario reference or priority outside table.
        Scenario => "Scenario reference or priority outside table",
        /// Invalid shaper configuration.
        Configuration => "Invalid shaper configuration",
        /// Missing or unordered clock levels.
        Map => "Missing or unordered clock levels",
        /// Inconsistent average and peak traffic.
        Bandwidth => "Inconsistent average and peak traffic",
        /// Bandwidth sum or clock out of range.
        Range => "Bandwidth sum or clock out of range",
        /// Client slot or bus width out of range.
        Client => "Client slot or bus width out of range",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Register not implemented on this block.
        Bank => "Register not implemented on this block",
    }
    /// Device faults.
    pub enum Fault {
        /// Register failed readback.
        Latch(usize) => "BTS register {:#x}",
        /// Clock request failed.
        Clock(hw::Kind) => "Clock provider {:?}",
    }
}
pub(crate) fn clock(e: clock::Error) -> Error {
    match e {
        clock::Error::Gone => Error::Gone,
        clock::Error::Device(clock::Fault::Provider(k)) => Error::Device(Fault::Clock(k)),
        _ => Invalid::State.into(),
    }
}

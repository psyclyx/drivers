//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Duplicate interface or invalid endpoint assignment.
        Function => "Invalid USB function assignment",
        /// USB descriptor output too small.
        Output => "Short USB descriptor buffer",
        /// Invalid ETR ring geometry, cursor or transfer size.
        Stream => "Invalid streaming configuration or range",
        /// Block change requires an idle output.
        Block => "stop USB before changing block size",
        /// Invalid CSR lifecycle.
        State => "Invalid CSR lifecycle",
        /// Invalid CSR feature set.
        Features => "Invalid CSR feature set",
        /// External control bank outside 0 through 3.
        Bank(u8) => "invalid event bank {}",
        /// Unaligned or unrepresentable threshold.
        Bytes(u64) => "invalid byte threshold {}",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Bulk transfers require at least full speed.
        LowSpeed => "USB bulk unavailable at low speed",
        /// CSR function absent from this aperture.
        Function => "CSR function absent from this aperture",
    }
    /// Device faults.
    pub enum Fault {
        /// CoreSight management failure.
        Component(coresight::Error) => "component {}",
        /// Byte counter or USB output already active.
        Busy => "Byte counter or USB output already active",
        /// Data register failed readback.
        Write(usize) => "write rejected at {}",
    }
}
pub(crate) fn access(e: coresight::Error) -> Error {
    if e == coresight::Error::Gone {
        Error::Gone
    } else {
        Fault::Component(e).into()
    }
}

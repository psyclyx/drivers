//! Controller errors and wait labels.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Operation incompatible with firmware state.
        State => "Operation incompatible with firmware state",
        /// Invalid mapping or DMA size.
        Size => "Invalid mapping or DMA size",
        /// Unaligned or overflowing DMA address.
        Alignment => "Unaligned or overflowing DMA address",
        /// Invalid ring consumer position.
        Cursor => "Invalid ring consumer position",
        /// Index outside firmware table.
        Index => "Index outside firmware table",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Protected firmware requires encrypted export.
        Sealed => "Protected firmware requires encrypted export",
        /// Firmware does not provide encrypted export.
        Plain => "Firmware does not provide encrypted export",
        /// Legacy firmware provides a string in place of a ring.
        Legacy => "Legacy firmware provides a string in place of a ring",
        /// Firmware exports only what is new.
        Extent => "Firmware exports only what is new",
    }
    /// Device faults.
    pub enum Fault {
        /// Secure firmware service.
        Monitor(scm::Error) => "SCM {}",
        /// Unknown encryption policy.
        Policy(u64) => "unrecognized encryption policy {:#x}",
        /// Malformed firmware table.
        Layout => "Malformed firmware table",
        /// Malformed producer position.
        Position => "Malformed producer position",
        /// Producer changed while taking a snapshot.
        Changed => "Producer changed while taking a snapshot",
    }
}

pub(crate) fn service(e: scm::Error) -> Error {
    if e == scm::Error::Gone {
        Error::Gone
    } else {
        Fault::Monitor(e).into()
    }
}

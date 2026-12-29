//! Common component management errors.
hw::errors! {
    /// Request errors.
    pub enum Invalid {
        /// Component already held by this owner.
        Held => "Component already held by this owner",
        /// No component claim.
        Unclaimed => "No component claim",
    }
    /// Device faults.
    pub enum Fault {
        /// Claim register transport failure.
        Transport(hw::Kind) => "claim transport {:?}",
        /// Component already in use.
        Claimed(u32) => "claim tags {:#x}",
        /// Self-hosted claim lost.
        Lost(u32) => "claim changed to {:#x}",
        /// Component software lock remains set.
        Locked => "Component software lock remains set",
        /// A control field did not latch.
        Write(usize) => "control field at {:#x}",
    }
}

/// Beside a driver's `hw::errors!` table, emit `access`, which turns a
/// component [`Error`] into the driver's own: a lost component is a lost
/// device, anything else is `Fault::Component`. Name the `Unsupported` row
/// for a page that is no PrimeCell to implement `hw::AmbaVocab` as well.
#[macro_export]
macro_rules! component_errors {
    ($identity:ident) => {
        impl hw::AmbaVocab for Vocab {
            const NOT_PRIME_CELL: Unsupported = Unsupported::$identity;
        }
        $crate::component_errors!();
    };
    () => {
        pub(crate) fn access(e: $crate::Error) -> Error {
            if e == $crate::Error::Gone {
                Error::Gone
            } else {
                Fault::Component(e).into()
            }
        }
    };
}

//! Pointing a device at a domain (Linux `iommu_ops::attach_dev` with a
//! paging domain; the blocking domain for detach).
//!
//! The implementor is the table that says which domain each device uses:
//! an SMMU stream table (StreamID → STE → context descriptor), a VT-d root
//! table (bus → context table → context entry). Changing it is a
//! control-path operation: the entry is published in steps the IOMMU
//! never sees torn, and the configuration caches are invalidated through
//! the channel `Q` the caller passes, so attach and detach are `async`.
//!
//! What stays per driver: the device id ([`Attach::Device`]: a StreamID,
//! a VT-d source id), bypass/pass-through entries (each driver's own
//! constructors), and what a domain must carry to be attachable (an SMMU
//! domain needs a context descriptor table; a VT-d domain is its own
//! context entry).

use core::future::Future;

use hw::Hal;

/// A device table that attaches devices to domains of type `Dom`,
/// invalidating through `Q`.
pub trait Attach<Dom: ?Sized, Q: ?Sized> {
    /// How the IOMMU names a requester.
    type Device: Copy;
    /// The driver's error.
    type Error;

    /// Translate `dev`'s DMA through `dom` from now on (whatever it used
    /// before), invalidating the IOMMU's cached configuration for it.
    fn attach_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        q: &mut Q,
        dev: Self::Device,
        dom: &Dom,
    ) -> impl Future<Output = Result<(), Self::Error>>;

    /// Block `dev`'s DMA (Linux's blocking domain): every access faults
    /// or aborts once this completes.
    fn detach_device<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        q: &mut Q,
        dev: Self::Device,
    ) -> impl Future<Output = Result<(), Self::Error>>;
}

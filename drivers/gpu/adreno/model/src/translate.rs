//! Where the GPU's memory requests go: the seam between this model and an
//! SMMU model.

use crate::violation::Violation;
use hw::BusAddr;
use sim::Ctx;

/// What a request does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Access {
    /// Fetch data.
    Read,
    /// Store data.
    Write,
    /// Fetch microcode.
    Execute,
}

/// Who inside the GPU asks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Client {
    /// The microcode engine's instruction fetch.
    Microcode,
    /// The CP reading the ring.
    Ring,
    /// The CP reading an indirect buffer.
    Stream,
    /// The CP's own data accesses for packets in the ring.
    Kernel,
    /// The CP writing the read pointer shadow.
    Shadow,
    /// The CP writing a fence.
    Fence,
    /// The CP's own data accesses for user packets.
    User,
    /// The shader cache.
    Uche,
    /// The render backend's colour cache.
    Ccu,
    /// Not a client: the table walker reading descriptors.
    Walker,
}

/// One request, for one address. The answer holds for its 4 KiB page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// Device virtual address.
    pub iova: u64,
    /// Direction.
    pub access: Access,
    /// Carries the privileged attribute.
    pub privileged: bool,
    /// Origin. Informative: it selects no table.
    pub client: Client,
}

/// Why there is no physical address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refused {
    /// The transaction ended with an abort. The GPU reads zeros, drops
    /// writes and goes on.
    Terminated,
    /// A fault holds the transaction. The GPU presents the same request
    /// again until the answer changes: resuming with *retry* walks again,
    /// resuming with *terminate* answers [`Refused::Terminated`] once.
    Stalled,
}

/// Address translation as the GPU sees it. [`Mmu`](crate::Mmu) is built in;
/// an adapter to a full SMMU model implements the same few methods.
pub trait Translate {
    /// The physical address of `request.iova`, or why not. Faults are
    /// recorded by the implementation.
    fn translate(&mut self, cx: &mut Ctx, request: Request) -> Result<BusAddr, Refused>;
    /// The CP loads `ttbr0` (table address and ASID) into context `bank`,
    /// as `CP_SMMU_TABLE_UPDATE` does. `false` if that bank is not the
    /// GPU's.
    fn switch_table(&mut self, cx: &mut Ctx, bank: u32, ttbr0: u64, contextidr: u32) -> bool;
    /// Is a transaction held by a fault nobody has resumed?
    fn stalled(&self) -> bool;
    /// May an unprivileged request write to `iova`? Looks without leaving a
    /// trace. An implementation that cannot tell says `false`.
    fn user_writable(&self, cx: &Ctx, iova: u64) -> bool {
        let _ = (cx, iova);
        false
    }
    /// CX lost power, and the registers with it.
    fn power_lost(&mut self) {}
    /// Mistakes noticed since the last call.
    fn take_violations(&mut self) -> Vec<Violation> {
        Vec::new()
    }
}

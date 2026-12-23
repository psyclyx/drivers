//! What a wait was for, what a caller got wrong, what is not here, and what
//! the hardware reported.
use crate::chip::Feature;
use iommu::arm::tree;

hw::errors! {
    /// Wait labels. Each rung of the bring-up ladder has its own.
    pub enum Wait {
        /// `power_on`: the shader core's power switch.
        ShaderOn => "SPTPRAC to power on",
        /// `power_off`: the same switch.
        ShaderOff => "SPTPRAC to power off",
        /// `boot`: `CP_ME_INIT` retired and the core idle.
        Boot => "the microcode to initialise",
        /// `leave_secure`: `CP_SET_SECURE_MODE` retired and the core idle.
        Secure => "the command processor to leave secure mode",
        /// `first_fence`: the first fence of the ring.
        Fence => "the first fence",
        /// `stop`: the ring to run dry and the core to go idle.
        Drain => "the core to go idle",
        /// `halt`, first part: the GX side of the bus.
        GxHalt => "the GX bus halt",
        /// `halt`, second part: no new requests.
        ClientHalt => "the bus to refuse new requests",
        /// `halt`, third part: outstanding requests drained.
        ArbHalt => "the bus to drain",
    }
    /// Request errors. Nothing has changed when one is returned.
    pub enum Invalid {
        /// Not possible in this lifecycle state.
        State => "wrong lifecycle state",
        /// The registers have no power.
        Asleep => "the GPU is powered down",
        /// The queue already tracks as many submissions as it can.
        Full => "the queue is full",
        /// Work is outstanding.
        Busy => "work is outstanding",
        /// Submissions wait to be replayed after a recovery.
        Replay => "submissions wait for replay",
        /// More streams than a submission may have.
        Streams { have: usize, max: usize } => "{have} streams, at most {max}",
        /// An empty, misaligned, oversized or unaddressable stream.
        Stream { va: u64 } => "bad command stream at {va:#x}",
        /// A buffer that is too small, not page aligned or not whole pages.
        Buffer { need: usize, have: usize } => "need {need} bytes in whole aligned pages, have {have}",
        /// A base the globals cannot live at.
        Globals { base: u64 } => "no room for the globals at {base:#x}",
        /// The range meets the globals or the on-chip memory window.
        Reserved { va: u64 } => "address {va:#x} is reserved",
        /// Access rights a user mapping cannot have on this chip.
        Protection => "unsupported access rights",
        /// Two address spaces with one ASID are in use at once.
        Asid(u16) => "ASID {} is still in use by another address space",
        /// Refused by the page table.
        Table(tree::Invalid) => "page table: {:?}",
        /// Not a microcode image.
        Image => "malformed microcode image",
    }
    /// What this version refuses.
    pub enum Unsupported {
        /// Microcode without `CP_WHERE_AM_I`.
        Microcode { version: u32 } => "microcode {version:#x} cannot report its read pointer",
        /// A fuse value outside the chip's table.
        SpeedBin(u32) => "unknown speed bin {}",
        /// Something an embedder may ask for that is not implemented.
        Feature(Feature) => "{:?}",
    }
    /// Device faults.
    pub enum Fault {
        /// `identify`: the always-on counter does not run at 19.2 MHz.
        Counter { ticks: u64, micros: u64 } => "always-on counter moved {ticks} ticks in {micros} us",
        /// The command processor reported an error while booting
        /// (`CP_INTERRUPT_STATUS`).
        Microcode { status: u32 } => "command processor error {status:#x} during boot",
        /// The caller could not open the context bank to the GPU.
        Aperture => "secure world refused the context bank aperture",
        /// The caller could not load the zap image.
        Zap => "secure world refused the zap image",
    }
}

/// The page table said no.
pub(crate) fn table(e: tree::Invalid) -> Error {
    Invalid::Table(e).into()
}

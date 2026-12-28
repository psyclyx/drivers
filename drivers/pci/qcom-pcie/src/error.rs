//! Attach, link, transport and provider errors.
use crate::Request;
hw::errors! {
    /// Bounded operations.
    pub enum Wait {
        /// PHY calibration after its register sequence.
        Phy => "PCIe PHY ready",
        /// Training until the data link layer is active.
        Link => "PCIe link training",
        /// Directed speed change.
        Change => "PCIe speed change",
        /// L0 or L0s after L1 was refused.
        Active => "PCIe L0",
        /// Link in L2 after PME turn-off.
        L2 => "PCIe L2 entry",
        /// Secondary errors during unwind.
        Release => "PCIe shutdown",
    }
    /// Settings rejected before access.
    pub enum Invalid {
        /// Phase of controller lifetime.
        State => "wrong root port state",
        /// Physical base, alignment or bus count of the ECAM window.
        Ecam => "invalid configuration aperture",
        /// Speed outside the scaled range, or a wait without pacing.
        Link => "invalid link request",
        /// Word count, offset or alignment of the PHY sequence.
        Phy => "invalid PHY sequence",
        /// Word count, offset or alignment of the state manager program.
        Sequencer => "invalid state manager program",
        /// Too many stream entries, duplicates or a chain past the table.
        Streams => "invalid stream table",
        /// Zero auxiliary clock or an L1 timeout beyond the counter.
        Clock => "invalid auxiliary clock or L1 timeout",
        /// Client number above 31.
        Client => "invalid L1 client",
    }
    /// Hardware limits.
    pub enum Unsupported {
        /// The port has no such capability.
        Capability => "PCIe capability missing",
        /// The port cannot train at the requested speed.
        Speed {max:u8} => "PCIe port is limited to Gen{max}",
    }
    /// Hardware and resource errors.
    pub enum Fault {
        /// A provider rejected the request.
        Resource {request:Request} => "resource request {request:?} failed",
        /// Unusable status.
        Link {status:u16} => "invalid PCIe link status {status:#x}",
        /// The endpoint lost the link.
        Down => "PCIe link down",
        /// Trained below the speed asked for.
        Speed {speed:u8} => "PCIe link stayed at Gen{speed}",
    }
}

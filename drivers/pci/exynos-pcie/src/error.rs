//! Attach, training, transport and power errors.
use crate::Resource;
hw::errors! {
    /// Bounded operations.
    pub enum Wait {
        /// External reference PLL.
        Reference => "PCIe reference PLL",
        /// PMA lock.
        Pll => "PCIe PMA PLL",
        /// Clock and data recovery.
        Cdr => "PCIe CDR lock",
        /// Lane offset calibration.
        Offset => "PCIe offset calibration",
        /// PHY shutdown.
        PowerDown => "PCIe PLL power off",
        /// Receiver eye monitor.
        Eye => "PCIe receiver sample",
        /// Training to L0.
        Link => "PCIe link training",
        /// Stable link after equalization.
        Stable => "PCIe link settling",
        /// Wait for translation region.
        Atu => "PCIe iATU enable",
        /// Directed change.
        Change => "PCIe link change",
        /// Return to L0.
        Exit => "PCIe L1 exit",
        /// Remote power acknowledgement.
        Ack => "PCIe PME turn-off ACK",
        /// Quiescent link.
        L2 => "PCIe L2 idle",
        /// Secondary errors during unwind.
        Release => "PCIe shutdown",
    }
    /// Settings rejected before access.
    pub enum Invalid {
        /// Phase of controller lifetime.
        State => "wrong root port state",
        /// Invalid link width, speed or training budget.
        Link => "invalid link request",
        /// Invalid primary/secondary/subordinate bus numbers.
        Bus => "invalid PCIe bus range",
        /// Unsupported clock or PHY setting.
        Tuning => "invalid PHY tuning",
        /// Invalid instruction assist image or mapping.
        Program => "invalid instruction assist configuration",
        /// Overflow, invalid alignment or empty region.
        Region => "invalid translation range",
        /// Region collides with another.
        Overlap => "overlapping translation ranges",
        /// Missing region, reserved or out of bounds.
        Index => "invalid iATU index",
        /// Invalid BAR assignment.
        Bar => "invalid memory BAR assignment",
        /// Invalid MSI address, vector, count or lease.
        Msi => "invalid PCIe MSI setting",
        /// No aligned run of available MSI vectors.
        Full => "MSI bank full",
        /// No such lane, phase or voltage.
        Eye => "invalid eye monitor sample",
        /// Service held interrupts before suspending.
        Pending => "PCIe interrupt pending",
        /// L1 blocker or requested state.
        Power => "invalid link power setting",
    }
    /// Hardware limits.
    pub enum Unsupported {
        /// No required capability in the endpoint.
        Capability => "PCIe power management capability missing",
        /// Missing or incompatible bridge header.
        Bridge {header:u8} => "invalid PCI bridge header {header:#x}",
    }
    /// Hardware and resource errors.
    pub enum Fault {
        /// A provider rejected the request.
        Resource {resource:Resource,enable:bool} => "resource {resource:?} enable={enable} failed",
        /// Shared power-management register provider failed.
        Pmu(hw::Kind) => "PCIe PHY power control ({:?})",
        /// The port trained at a lower speed or width.
        Downgrade {speed:u8, width:u8} => "PCIe trained to Gen{speed} x{width}",
        /// Unusable status.
        Link {status:u16} => "invalid PCIe link status {status:#x}",
        /// Downstream device lost the link.
        Down => "PCIe link down",
        /// Readback failure.
        Readback {offset:usize, wanted:u32, got:u32} => "PCIe register {offset:#x} wanted {wanted:#x}, got {got:#x}",
        /// BAR programming failed.
        Bar {index:u8} => "BAR {index} readback failed",
    }
}

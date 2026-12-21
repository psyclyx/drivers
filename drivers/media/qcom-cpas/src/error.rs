//! Version, power and interconnect failures.
hw::errors! {
    /// Q-channel waits.
    pub enum Wait{
        /// Optional wake verification.
        Active=>"CAMNOC QACCEPTN",
        /// Quiescence.
        Idle=>"CAMNOC idle",
    }
    /// Bad configuration, client request or lifecycle transition.
    pub enum Invalid{
        /// Timed polls must make progress.
        Interval=>"invalid Q-channel interval",
        /// Request invalid in this stage.
        State=>"invalid CPAS state",
        /// No such port or LUT on the detected revision.
        Port=>"unsupported arbitration port or LUT",
        /// All edges must point from a lower node index to a higher index.
        Tree=>"invalid CPAS topology",
        /// Reference to an unregistered client.
        Client(u8)=>"invalid CPAS client {}",
        /// A path does not belong to that client.
        Path(u8)=>"invalid traffic path {}",
        /// Inactive clients may not vote.
        Inactive=>"inactive CPAS client",
        /// No nonzero AHB operating point for this corner.
        Level(u8)=>"invalid CPAS performance level {}",
        /// Operating point frequencies or corner IDs are out of order.
        Table=>"invalid CPAS operating point table",
        /// A clock or vector update still needs completion.
        Pending=>"CPAS resource changes pending",
        /// Invalid bus width or history length.
        Width=>"invalid clock or vote window width",
        /// Accumulated traffic or clock exceeds the representable range.
        Overflow=>"CPAS bandwidth overflow",
    }
    /// Revision restrictions.
    pub enum Unsupported{
        /// No CSID 5.3 third frontend on this revision.
        Fuses=>"TFE2 capability registers not available",
        /// Camera and CPAS register pair.
        Version(u64)=>"unsupported Titan and CPAS revision {:#x}",
    }
    /// Hardware-reported failures.
    pub enum Fault{
        /// Clock provider rejected an update.
        Clock(hw::Kind)=>"CPAS clock request failed {:?}",
        /// Interconnect provider rejected a bandwidth vector.
        Fabric(hw::Kind)=>"CPAS fabric request failed {:?}",
        /// QDENY asserted on the final quiescence probe.
        Denied=>"CAMNOC refused quiescence",
        /// IRQ source could not be armed.
        Config(u32)=>"CAMNOC sideband enable read back {:#x}",
    }
}

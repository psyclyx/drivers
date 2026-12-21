//! Failures are classified independently of the selected transport.
hw::errors! {
    /// Bounded hardware waits.
    pub enum Wait{
        /// Polling for a completion.
        Frame=>"rotator completion",
        /// Polling for an idle engine.
        Idle=>"rotator idle",
        /// Polling after a soft reset.
        Reset=>"rotator reset",
        /// VBIF XIN halt or release.
        Halt=>"rotator memory interface",
    }
    /// Invalid resources, lifecycle or work requests.
    pub enum Invalid{
        /// Conflicting lifecycle transition.
        State=>"rotator state",
        /// Invalid hardware policy or timeouts.
        Config=>"rotator configuration",
        /// The selected queue cannot accept the job now.
        Busy=>"rotator busy",
        /// DMA range, alignment, conflict or stale handle.
        Buffer(blit::Error)=>"rotator buffer {:?}",
        /// Protected read and write domains do not match the active session.
        Protection=>"rotator protection domain",
        /// Missing, overlapping or invalid software timestamp area.
        Scratch=>"rotator timestamp buffer",
        /// Rate, factor or performance calculation outside the supported domain.
        Rate=>"rotator rate",
        /// Geometry, stride, sampling, field or compression alignment.
        Geometry=>"rotator geometry",
        /// Mismatched component representation.
        Pair=>"rotator format pair",
        /// Inline cache policy exceeded the caller's grant.
        Cache=>"rotator cache",
        /// Unavailable inline mode or transition.
        Inline=>"rotator inline",
        /// Malformed register DMA program.
        Program=>"rotator register DMA program",
        /// An IRQ snapshot arrived out of sequence.
        Event=>"rotator completion event",
    }
    /// Unsupported hardware and surface operations.
    pub enum Unsupported{
        /// Unknown MDSS revision.
        Mdss(u32)=>"rotator MDSS revision {:#x}",
        /// Unknown rotator revision.
        Revision(u32)=>"rotator revision {:#x}",
        /// Unsupported sampling, depth, modifier or access direction.
        Format=>"rotator format",
        /// Unsupported scaling ratio.
        Scale=>"rotator downscale",
    }
    /// Hardware protocol errors requiring recovery.
    pub enum Fault{
        /// Register DMA watchdog or command fault.
        RegisterDma(u32)=>"rotator register DMA {:#x}",
        /// Rotation engine reported a fault.
        Status(u32)=>"rotator status {:#x}",
        /// Compression engine reported an error.
        Compression(u32)=>"rotator compression {:#x}",
        /// VBIF transaction error for one of the two clients.
        Bus(u32)=>"rotator VBIF fault {:#x}",
        /// Unexpected timestamp or completion.
        Sequence(u32)=>"rotator timestamp {:#x}",
        /// Reset, identity or mode changed with active work.
        Reset=>"rotator reset detected",
        /// A programmed control word failed readback.
        Control(u32)=>"rotator control {:#x}",
        /// Secure stream routing or context-bank operation failed.
        Security(scm::Error)=>"rotator stream switch {:?}",
        /// External power or bus vote failed.
        Vote(hw::Kind)=>"rotator resource vote {:?}",
    }
}

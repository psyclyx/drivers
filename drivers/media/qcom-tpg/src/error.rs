//! Invalid generator requests and hardware readback failures.
hw::errors! {
    /// Bounded enable readback.
    pub enum Wait{
        /// Enable latch in the generator control register.
        Enable=>"TPG enable latch",
        /// The running generator takes over a new program, 1.0.4.
        Update=>"TPG register update",
    }
    /// Rejected before programming.
    pub enum Invalid{
        /// Unexpected lifecycle operation.
        State=>"invalid TPG state",
        /// Another producer is active.
        Busy=>"TPG already running",
        /// The supplied index cannot identify a bit of the TOP mux.
        Index(u8)=>"invalid TPG mux index {}",
        /// Four-bit VC.
        Channel(u8)=>"invalid TPG virtual channel {}",
        /// One to four contiguous slots with distinct data types required.
        Slots=>"invalid TPG slot list",
        /// Height field or CSI packet length would overflow or truncate.
        Geometry=>"invalid TPG image dimensions",
        /// Horizontal and vertical fields are 12 bits.
        Blanking=>"invalid TPG blanking fields",
        /// LFSR seed cannot be zero.
        Seed=>"invalid TPG seed",
        /// Timed polling requires a nonzero interval.
        Interval=>"invalid TPG poll interval",
    }
    /// Encoder and revision constraints.
    pub enum Unsupported{
        /// Failed optional revision check.
        Version(u32)=>"unsupported TPG revision {:#x}",
        /// RAW format lacks a generator mode.
        Format(u8)=>"unsupported TPG RAW{}",
    }
    /// Selection or mode failed to latch.
    pub enum Fault{
        /// TOP mux readback disagrees.
        Mux(u32)=>"TPG mux read back {:#x}",
        /// Control bits disagree.
        Control(u32)=>"TPG control read back {:#x}",
    }
}

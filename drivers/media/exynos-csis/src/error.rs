//! CSIS request errors, status failures and deadlines.
hw::errors! {
    /// Bounded hardware transitions.
    pub enum Wait{
        /// Soft reset.
        Reset=>"CSIS reset",
        /// End of frame for one output.
        Frame(u8)=>"CSIS frame end for channel {}",
        /// All selected local output frame ends.
        Outputs(u32)=>"CSIS frame ends for outputs {:#x}",
        /// Selected data lanes stop.
        Idle=>"CSIS lane stop",
    }
    /// Invalid input or owner action.
    pub enum Invalid{
        /// Lane routing must be native and consecutive.
        Lanes=>"invalid CSIS lane order",
        /// Output outside the revision or missing from the program.
        Channel(u8)=>"invalid CSIS output {}",
        /// No streams selected, or CH0-only with the wrong outputs.
        Routes=>"invalid CSIS route set",
        /// Two packet filters select the same traffic.
        Ambiguous(u8)=>"ambiguous CSIS input at output {}",
        /// Invalid line selection or empty frame.
        Geometry=>"invalid CSIS dimensions",
        /// Unsupported option bits.
        Options(u8)=>"invalid CSIS options {:#x}",
        /// Invalid polling interval.
        Interval=>"invalid CSIS polling interval",
        /// Invalid lifecycle action.
        State=>"invalid CSIS state",
        /// An enabled link belongs to another owner.
        Busy=>"CSIS already enabled",
    }
    /// Link and format restrictions.
    pub enum Unsupported{
        /// Unrecognized or unexpected link revision.
        Revision(u32)=>"unsupported CSIS revision {:#x}",
        /// Unsupported format, decompression or RGB swap.
        Format(u8)=>"unsupported CSIS format {:#x}",
        /// Pixel width unavailable.
        Pixels=>"unsupported CSIS pixel mode",
    }
    /// Hardware failures.
    pub enum Fault{
        /// A programmed field did not latch.
        Readback{offset:usize,observed:u32}=>"CSIS register {offset:#x} returned {observed:#x}",
        /// Packet or framing errors. [`crate::Controller::last_fault`] retains the details.
        Link{receiver:u32,summary:u32}=>"CSIS receiver {receiver:#x}, channel summary {summary:#x}",
    }
}

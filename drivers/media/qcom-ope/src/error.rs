//! Reset, validation, queue and hardware failures.
hw::errors! {
    /// Bounded waits.
    pub enum Wait{
        /// TOP reset.
        Top=>"OPE TOP reset",
        /// Fetch engine reset.
        Read=>"OPE read bus reset",
        /// Direct stripe completion.
        Stripe=>"OPE stripe",
    }
    /// Malformed client request.
    pub enum Invalid{
        /// Timed polling needs a nonzero interval.
        Interval=>"invalid OPE poll interval",
        /// Incompatible lifecycle stage.
        State=>"invalid OPE state",
        /// A job or its output is still live.
        Busy=>"OPE job outstanding",
        /// Mismatched or expired token.
        Job=>"stale OPE job",
        /// A caller must retire the CDM operation first.
        Dispatch=>"OPE dispatcher outstanding",
        /// Job sequence space exhausted.
        Exhausted=>"OPE job counter exhausted",
        /// DMA mapping, alignment or bounds.
        Buffer=>"invalid OPE DMA range",
        /// Both arenas must already be assigned to the protected camera.
        Protection=>"invalid OPE protected buffer pair",
        /// Overlapping output planes or input and output mappings.
        Overlap=>"overlapping OPE planes",
        /// Width, height, stride or packing group.
        Geometry=>"invalid OPE plane geometry",
        /// Invalid plane set or conflicting output.
        Planes=>"invalid OPE plane selection",
        /// Invalid frame count.
        Batch=>"invalid OPE batch",
        /// Invalid stripe count or group selection.
        Stripes=>"invalid OPE stripe group",
        /// Register outside an allowed image processing block.
        Tuning=>"invalid OPE tuning register",
        /// Malformed dispatcher command.
        Command=>"invalid OPE command",
        /// Scratch array too short for the complete program.
        Capacity(usize)=>"OPE program requires {} dwords",
    }
    /// Unsupported hardware or data path.
    pub enum Unsupported{
        /// Incompatible OPE core.
        Version(u32)=>"unsupported OPE version {:#x}",
        /// Direct writes cannot issue DMI transfers.
        Dmi=>"OPE DMI requires a dispatcher",
    }
    /// Device-side errors.
    pub enum Fault{
        /// The TOP or a processor rejected the configuration.
        Top(u32)=>"OPE processing violation {:#x}",
        /// Read bus violation.
        Read(u32)=>"OPE read bus error {:#x}",
        /// Write bus or image size violation.
        Write(u32)=>"OPE write bus error {:#x}",
        /// IRQ mask readback failed.
        Mask(u32)=>"OPE interrupt mask read back {:#x}",
        /// CDM failed before idle and was externally aborted.
        Dispatch=>"OPE command stream aborted",
    }
}

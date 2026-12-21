//! State, firmware protocol and memory failures.
hw::errors! {
    /// Hardware and response deadlines.
    pub enum Wait{
        /// Wait for the firmware ready bit.
        Ready=>"MFC firmware ready",
        /// Wait for the NAL engine ready bit.
        QueueReady=>"MFC NAL engine ready",
        /// Wait for firmware boot.
        Boot=>"MFC firmware boot",
        /// Wait for direct command completion.
        Command=>"MFC command",
        /// Wait for a queued frame.
        Queue=>"MFC NAL completion",
        /// Wait for bus reset acknowledgement.
        BusReset=>"MFC bus reset",
        /// Wait for outstanding memory traffic.
        BusIdle=>"MFC bus idle",
    }
    /// Invalid arguments and ownership.
    pub enum Invalid{
        /// Lifecycle stage excludes this operation.
        State=>"invalid MFC state",
        /// Secure engine, IOVA or storage policy is inconsistent.
        Security=>"invalid MFC protection configuration",
        /// Another command or mode owns the engine.
        Busy=>"MFC engine busy",
        /// Invalid wait policy.
        Interval=>"invalid MFC poll interval",
        /// Impossible slot count or full table.
        Capacity=>"MFC slot limit",
        /// DMA window, length or alignment.
        Buffer=>"invalid MFC DMA mapping",
        /// Overlapping DMA mappings.
        Overlap=>"overlapping MFC mappings",
        /// Supply a nonempty firmware image fitting its allocation.
        Image=>"invalid MFC firmware image",
        /// Too little contiguous scratch or context memory.
        Workspace(u32)=>"MFC requires {} workspace bytes",
        /// Required allocation size cannot be represented.
        Overflow=>"MFC allocation overflow",
        /// Invalid coded size, crop or surface layout.
        Geometry=>"invalid MFC geometry",
        /// Pixel packing incompatible with codec or sequence.
        Format=>"invalid MFC format",
        /// Invalid frame, tag or payload range.
        Video(video::Error)=>"MFC frame queue {:?}",
        /// Sequence number exhausted.
        Exhausted=>"MFC generation exhausted",
        /// Expired or unknown context handle.
        Session=>"invalid MFC instance",
        /// Expired command ticket.
        Job=>"invalid MFC command ticket",
        /// The codec direction or instance state disallows the operation.
        Operation=>"invalid MFC operation",
        /// Inconsistent encoder or decoder parameters.
        Parameters=>"invalid MFC parameters",
        /// Unsupported control address or value.
        Control(u32)=>"invalid MFC control {:#x}",
        /// Missing physical cache partition or incompatible hint.
        Partition=>"MFC system cache partition",
        /// Invalid clock rate.
        Frequency=>"invalid MFC frequency",
        /// Missing or inconsistent QoS data.
        Qos=>"invalid MFC QoS policy",
        /// Invalid supplemental data.
        Metadata=>"invalid MFC metadata",
        /// No ready firmware slot for a nonblocking submission.
        NotReady=>"MFC firmware not ready",
        /// The NAL queue cannot accept another request.
        Full=>"MFC NAL queue full",
        /// Invalid command queue layout.
        Ring=>"invalid MFC NAL ring",
    }
    /// Unsupported firmware or hardware option.
    pub enum Unsupported{
        /// Mismatched version from SYS_INIT.
        Version(u32)=>"unsupported MFC firmware interface {:#x}",
        /// Unknown codec or unsupported direction.
        Codec=>"unsupported MFC codec",
        /// Raw image format unavailable on this path.
        Format=>"unsupported MFC surface",
        /// The firmware or engine lacks requested features.
        Features(u32)=>"missing MFC feature mask {:#x}",
        /// The requested operation requires direct registers.
        Direct=>"MFC direct command required",
    }
    /// Hardware or firmware response failures.
    pub enum Fault{
        /// A platform resource update failed or timed out.
        Resource(hw::Kind)=>"MFC resource {:?}",
        /// Secure firmware or IP protection request failed.
        Protection(smccc::exynos::media::Error)=>"MFC protection {:?}",
        /// SSMT cache routing failed.
        Route(gs_ssmt::Error)=>"MFC physical cache route {:?}",
        /// AXI attributes did not latch.
        AxCache(u32)=>"MFC SYSREG AXI attributes {:#x}",
        /// Reset or state readback failed.
        Reset(u32)=>"MFC reset status {:#x}",
        /// Firmware returned an error.
        Firmware(u32)=>"MFC firmware error {:#x}",
        /// Unexpected or malformed interrupt code.
        Reply(u32)=>"unexpected MFC reply {:#x}",
        /// Invalid instance returned by firmware.
        Instance(u32)=>"invalid MFC instance {:#x}",
        /// Invalid decoded sequence parameters.
        Sequence=>"invalid MFC sequence report",
        /// Invalid firmware-reported frame length.
        Length(u32)=>"invalid MFC frame length {}",
        /// A display or source address does not name a pending frame.
        Address(u32)=>"unmatched MFC frame address {:#x}",
        /// Inconsistent firmware reference mask.
        References=>"invalid MFC reference mask",
        /// Unknown sequence number, marker or queue index.
        Ring(u32)=>"invalid MFC NAL response {:#x}",
        /// Invalid metadata returned by firmware.
        Metadata=>"invalid MFC metadata response",
    }
}

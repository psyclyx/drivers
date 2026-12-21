//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Wait for the IPA microcontroller.
        Handoff => "Wait for the IPA microcontroller",
        /// Wait for a microcontroller command.
        Command => "Wait for a microcontroller command",
        /// Wait for primary and secondary producer delay.
        Delay => "Wait for primary and secondary producer delay",
        /// Wait for closed receive aggregation.
        Aggregate => "Wait for closed receive aggregation",
        /// Wait for GSI completion.
        Transfer => "Wait for GSI completion",
        /// Wait for tagged pipeline drain.
        Pipeline => "Wait for tagged pipeline drain",
        /// Wait for remote GSI command.
        Remote => "Wait for remote GSI command",
        /// Wait for modem response.
        Modem => "Wait for modem response",
        /// Allow microcontroller state capture.
        Settle => "Allow microcontroller state capture",
        /// Retry microcontroller command.
        Retry => "Retry microcontroller command",
    }
    /// Request errors.
    pub enum Invalid {
        /// Operation in wrong controller state.
        State => "Operation in wrong controller state",
        /// Resource in use.
        Busy => "Resource in use",
        /// Receiver wake sources must be armed before retention.
        Wake => "Endpoint wake not enabled",
        /// Invalid clock or bus configuration.
        Clock => "Invalid clock or bus configuration",
        /// Invalid SRAM mapping or partition.
        Geometry => "Invalid SRAM mapping or partition",
        /// Overlapping regions or canaries.
        Guard => "Overlapping regions or canaries",
        /// Invalid table or statistics plan.
        Table => "Invalid table or statistics plan",
        /// Invalid endpoint number or allocation.
        Endpoint => "Invalid endpoint number or allocation",
        /// Invalid DMA or status destination.
        Target => "Invalid DMA or status destination",
        /// Invalid resource group.
        Resource => "Invalid resource group",
        /// Invalid parameter for this direction.
        Direction => "Invalid parameter for this direction",
        /// Time cannot be represented.
        Timer => "Time cannot be represented",
        /// Invalid aggregation geometry.
        Aggregation => "Invalid aggregation geometry",
        /// Invalid header format.
        Header => "Invalid header format",
        /// Channel or queue does not match binding.
        Channel => "Channel or queue does not match binding",
        /// Invalid DMA or scratch storage.
        Buffer => "Invalid DMA or scratch storage",
        /// Insufficient credits or buffer space.
        Capacity => "Insufficient credits or buffer space",
        /// Invalid or overlapping range.
        Segment => "Invalid or overlapping range",
        /// Invalid buffer index or ownership.
        Slot => "Invalid buffer index or ownership",
        /// Invalid immediate command or rule.
        Wire(ipa::Error) => "IPA format {0:?}",
        /// GSI rejected request.
        Gsi(qcom_gsi::Invalid) => "GSI {0}",
        /// Invalid modem message.
        Message => "Invalid modem message",
        /// Invalid SMP2P signal mapping.
        Signals => "Invalid SMP2P signal mapping",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Incompatible endpoint layout.
        Flavor => "Incompatible endpoint layout",
        /// Unknown IP Accelerator revision.
        Version => "Unknown IP Accelerator revision",
        /// Unsupported microcontroller firmware.
        Firmware => "Unsupported microcontroller firmware",
        /// Incompatible DMA engine.
        Gsi => "Incompatible DMA engine",
        /// Unsupported modem service.
        Service => "Unsupported modem service",
    }
    /// Device faults.
    pub enum Fault {
        /// SRAM canary changed.
        Guard(u16) => "SRAM guard at {0:#x}",
        /// Unexpected revision at runtime.
        Revision(u32) => "IPA revision changed to {0:#x}",
        /// IPA interrupt fault.
        Control(u32) => "IPA interrupt fault {0:#x}",
        /// Microcontroller error.
        Uc(u32) => "microcontroller error {0:#x}",
        /// Unexpected microcontroller response.
        Reply(u32) => "microcontroller response {0:#x}",
        /// Microcontroller rejected request.
        Status(u8) => "microcontroller status {0:#x}",
        /// GSI transfer failed.
        Completion(u8) => "GSI transfer code {0:#x}",
        /// DMA engine failure.
        Gsi(qcom_gsi::Fault) => "GSI {0}",
        /// GSI acknowledged flow control without placing the channel on hold.
        Flow(u8) => "GSI channel {0} did not enter flow control",
        /// A static endpoint setting failed readback.
        Endpoint(usize) => "IPA endpoint register {0:#x} failed readback",
        /// Unrecognized DMA completion.
        Mismatch => "Unrecognized DMA completion",
        /// Malformed LAN status.
        Report => "Malformed LAN status",
        /// Interconnect or clock provider failure.
        Vote(hw::Kind) => "Resource vote {0:?}",
        /// Modem transport failed.
        Transport => "Modem transport failed",
        /// Malformed modem reply.
        Message => "Malformed modem reply",
        /// Modem declined configuration.
        Modem(u16) => "modem error {0:#x}",
    }
}

pub(crate) fn wire(e: ipa::Error) -> Error {
    Invalid::Wire(e).into()
}
pub(crate) fn engine(e: qcom_gsi::Error) -> Error {
    match e {
        qcom_gsi::Error::Timeout {
            waiting_for,
            timeout,
        } => Error::Timeout {
            waiting_for: if waiting_for == qcom_gsi::Wait::Remote {
                Wait::Remote
            } else {
                Wait::Transfer
            },
            timeout,
        },
        qcom_gsi::Error::Gone => Error::Gone,
        qcom_gsi::Error::Invalid(i) => Invalid::Gsi(i).into(),
        qcom_gsi::Error::Unsupported(_) => Unsupported::Gsi.into(),
        qcom_gsi::Error::Device(f) => Fault::Gsi(f).into(),
    }
}

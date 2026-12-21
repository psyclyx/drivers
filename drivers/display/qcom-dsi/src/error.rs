//! Controller errors and wait labels.
hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Embedded command completion.
        Command => "Embedded command completion",
        /// D-PHY reference ready.
        Reference => "D-PHY reference ready",
        /// Lane stop state.
        Stop => "Lane stop state",
        /// Ultra-low-power lane state.
        Ulps => "Ultra-low-power lane state",
        /// PLL lock.
        Lock => "PLL lock",
        /// Lane FIFOs empty.
        Drain => "Lane FIFOs empty",
    }
    /// Request errors.
    pub enum Invalid {
        /// Host or PHY in the wrong state.
        State => "Host or PHY in the wrong state",
        /// A buffered timing update still needs a frame interrupt.
        Busy => "Video timing or command batch pending",
        /// Invalid display timing or lane map.
        Link => "Invalid display timing or lane map",
        /// Clock timing out of range.
        Timing => "Clock timing out of range",
        /// Invalid DSI packet or receive length.
        Message => "Invalid DSI packet or receive length",
        /// Unaligned or unreachable command buffer.
        Address => "Unaligned or unreachable command buffer",
        /// Unrealizable clock rate.
        Rate => "Unrealizable clock rate",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Command or readback too large for hardware or supplied buffer.
        Size => "Command or readback too large for hardware or supplied buffer",
        /// Unsupported DSC slice packing.
        Compression => "Unsupported DSC slice packing",
    }
    /// Device faults.
    pub enum Fault {
        /// Live register did not match the requested video setup.
        Handoff(u32) => "Unexpected DSI setup at offset {:#x}",
        /// Retention control failed to latch a requested edge or gate.
        Power(u32) => "Unexpected retention state at offset {:#x}",
        /// Dynamic clock gates did not reach their requested state.
        Gates(u32) => "Unexpected DSI clock gates {:#x}",
        /// Engine enable readback did not match the requested state.
        Engines(u32) => "Unexpected DSI engines {:#x}",
        /// Interrupt mask readback did not match the requested state.
        Interrupts(u32) => "Unexpected DSI interrupt mask {:#x}",
        /// Controller error interrupt.
        Status(u32) => "DSI status {:#x}",
        /// Peripheral or receive error.
        Ack(u32) => "DSI acknowledgment {:#x}",
        /// Overrun or underrun.
        Fifo(u32) => "DSI FIFO {:#x}",
        /// Hardware timeout.
        Timeout(u32) => "DSI timeout {:#x}",
        /// Data lane zero error.
        Lane(u32) => "D-PHY lane {:#x}",
        /// PLL unlocked.
        Clock => "PLL unlocked",
        /// Malformed or inconsistent reply.
        Response => "Malformed or inconsistent reply",
        /// Lane configuration with PLL running.
        Pll => "Lane configuration with PLL running",
    }
}
impl From<dsi::handoff::Mismatch> for Fault {
    fn from(dsi::handoff::Mismatch(r): dsi::handoff::Mismatch) -> Self {
        Self::Handoff(r.offset as u32)
    }
}

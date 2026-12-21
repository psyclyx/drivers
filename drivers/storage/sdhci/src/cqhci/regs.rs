//! JEDEC CQHCI register offsets relative to the caller's queue mapping.
//! Linux `drivers/mmc/host/cqhci.h` and `sdhci-msm.c`.

hw::regs! {
    /// CQHCI v1 and the revised SDCC vendor extension. TDBR publishes tasks.
    pub map CQHCI{
        /// Command queue version.
        VER:u32=0x00,unordered;
        /// Queue capabilities including inline crypto.
        CAP:u32=0x04,unordered;
        /// Enable, descriptor size, crypto and direct commands.
        CFG:u32=0x08,unordered;
        /// Halt and task clear.
        CTL:u32=0x0c,unordered;
        /// Interrupt status (W1C).
        IS:u32=0x10,unordered;
        /// Interrupt status enable.
        ISTE:u32=0x14,unordered;
        /// Interrupt signal enable.
        ISGE:u32=0x18,unordered;
        /// Interrupt coalescing.
        IC:u32=0x1c,unordered;
        /// Task descriptor list base address, low word.
        TDLBA:u32=0x20;
        /// Task descriptor list base address, high word.
        TDLBAU:u32=0x24;
        /// Task doorbell (W1S).
        TDBR:u32=0x28;
        /// Completed tags (W1C).
        TCN:u32=0x2c,unordered;
        /// Device queue status.
        DQS:u32=0x30,unordered;
        /// Device pending tasks.
        DPT:u32=0x34,unordered;
        /// Task clear mask.
        TCLR:u32=0x38,unordered;
        /// Send-status configuration.
        SSC1:u32=0x40,unordered;
        /// Relative card address for status checks.
        SSC2:u32=0x44,unordered;
        /// Direct command response.
        CRDCT:u32=0x48,unordered;
        /// Response mode error mask.
        RMEM:u32=0x50,unordered;
        /// Task error information.
        TERRI:u32=0x54,unordered;
        /// Last command response index.
        CRI:u32=0x58,unordered;
        /// Last command response argument.
        CRA:u32=0x5c,unordered;
        /// SDCC v5 CQHCI vendor configuration.
        VENDOR_CFG1:u32=0xa00,unordered;
    }
}
/// CQHCI_CAP_CS.
pub const CS: u32 = 1 << 28;
/// Enable the engine.
pub const ENABLE: u32 = 1;
/// Enable inline crypto.
pub const ICE_ENABLE: u32 = 1 << 1;
/// 128-bit task descriptors.
pub const TASK_128: u32 = 1 << 8;
/// Enable the dedicated direct-command slot.
pub const DCMD: u32 = 1 << 12;
/// Request halt, reads back when halted.
pub const HALT: u32 = 1;
/// Flush the host queue.
pub const CLEAR_ALL_TASKS: u32 = 1 << 8;
/// Halt complete.
pub const HAC: u32 = 1;
/// Task complete.
pub const TCC: u32 = 1 << 1;
/// Response error.
pub const RED: u32 = 1 << 2;
/// Tasks cleared.
pub const TCL: u32 = 1 << 3;
/// General crypto error.
pub const GCE: u32 = 1 << 4;
/// Invalid crypto configuration.
pub const ICCE: u32 = 1 << 5;
/// All queue errors.
pub const ERRORS: u32 = RED | GCE | ICCE;
/// Normal completion and error interrupts.
pub const IRQS: u32 = TCC | ERRORS;
/// SDHCI command, data, bus-power, and ADMA errors.
pub const HOST_ERRORS: u32 = 0x02ff_0000;
/// SDHCI interrupt mask while the queue owns the host.
pub const HOST_IRQS: u32 = HOST_ERRORS | 1 << 14;
/// Preserve state over a queue enable.
pub const DIS_RST_ON_CQ_EN: u32 = 3 << 13;
/// Request status following a direct command.
pub const SEND_STATUS_TRIGGER: u32 = 1 << 31;

//! One register view per hardware mailbox. Offsets are relative to
//! the base of that aperture, independent of processor assignment.
pub mod callisto {
    //! linux: callisto/mailbox-regs.h, gxp-mailbox-regs.h.
    hw::regs! {
        /// Callisto DSP mailbox.
        pub map CALLISTO {
            /// MCU control, write one to reset mailbox hardware.
            RESET: u32 = 0x000, unordered;
            /// Trigger a host-to-device interrupt.
            INTGR0: u32 = 0x020;
            /// Host-to-device masked status.
            INTMSR0: u32 = 0x030, unordered;
            /// Clear device-to-host sources.
            INTCR1: u32 = 0x044, unordered;
            /// Device-to-host interrupt mask.
            INTMR1: u32 = 0x048, unordered;
            /// Device-to-host raw interrupt status.
            INTSR1: u32 = 0x04c, unordered;
            /// Device-to-host masked status.
            INTMSR1: u32 = 0x050, unordered;
            /// Host sets ready after programming both queues.
            STATUS: u32 = 0x080;
            /// Address of the shared 24-byte descriptor.
            DESCRIPTOR: u32 = 0x084;
            /// High command tail, low response head.
            HOST: u32 = 0x088;
            /// High command head, low response tail.
            DEVICE: u32 = 0x08c, unordered;
            /// Processor control word.
            CONTROL: u32 = 0x0b0, unordered;
        }
    }
}
pub mod rio {
    //! linux: edgetpu-mailbox.h packed context and queue CSR layouts.
    hw::regs! {
        /// Rio TPU mailbox.
        pub map RIO {
            /// Activate this context.
            ENABLE: u32 = 0x000;
            /// Context priority.
            PRIORITY: u32 = 0x004, unordered;
            /// Command doorbell enable.
            COMMAND_ENABLE: u32 = 0x008, unordered;
            /// Ring on tail write for peer-owned queues.
            COMMAND_AUTO: u32 = 0x00c, unordered;
            /// Clear command doorbell.
            COMMAND_CLEAR: u32 = 0x010, unordered;
            /// Command queue address bits 31 to 0.
            COMMAND_LOW: u32 = 0x014, unordered;
            /// Command queue address bits 35 to 32.
            COMMAND_HIGH: u32 = 0x018, unordered;
            /// Command entry count.
            COMMAND_SIZE: u32 = 0x01c, unordered;
            /// Response doorbell enable.
            RESPONSE_ENABLE: u32 = 0x020, unordered;
            /// Ring on firmware tail update.
            RESPONSE_AUTO: u32 = 0x024, unordered;
            /// Response queue address bits 31 to 0.
            RESPONSE_LOW: u32 = 0x028, unordered;
            /// Response queue address bits 35 to 32.
            RESPONSE_HIGH: u32 = 0x02c, unordered;
            /// Response entry count.
            RESPONSE_SIZE: u32 = 0x030, unordered;
            /// Driver interface version on KCI.
            VERSION: u32 = 0x034, unordered;
            /// Firmware boot stage on KCI.
            BOOT: u32 = 0x038, unordered;
            /// Reserved context words.
            SPARE: u32 = 0x03c, array(2,4), unordered;
            /// Ring command doorbell.
            KICK: u32 = 0x1000;
            /// Command doorbell state.
            COMMAND_STATUS: u32 = 0x1004, unordered;
            /// Command consumer cursor.
            COMMAND_HEAD: u32 = 0x1008, unordered;
            /// Command producer cursor.
            COMMAND_TAIL: u32 = 0x100c;
            /// Command queue configuration.
            COMMAND_CONFIG: u32 = 0x1010, unordered;
            /// Command error status.
            COMMAND_ERROR: u32 = 0x1014, unordered;
            /// Ring response doorbell.
            RESPONSE_SET: u32 = 0x1800, unordered;
            /// Acknowledge response doorbell.
            RESPONSE_CLEAR: u32 = 0x1804, unordered;
            /// Response interrupt status.
            RESPONSE_STATUS: u32 = 0x1808, unordered;
            /// Response consumer cursor.
            RESPONSE_HEAD: u32 = 0x180c;
            /// Response producer cursor.
            RESPONSE_TAIL: u32 = 0x1810, unordered;
            /// Response queue configuration.
            RESPONSE_CONFIG: u32 = 0x1814, unordered;
            /// Response error status.
            RESPONSE_ERROR: u32 = 0x1818, unordered;
        }
    }
}

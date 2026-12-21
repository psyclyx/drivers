//! Shared SRAM structures in fw_header/{framework,common}.h.
//! These offsets are relative to each structure. All pointers are SRAM offsets.
pub use gs_mailbox::regs::MBOX;
hw::regs! {
    /// ACPM framework.
    pub map FRAMEWORK {
        /// Plugin array offset.
        PLUGINS: u32 = 0x00, unordered;
        /// Plugin count.
        NUM_PLUGINS: u32 = 0x04, unordered;
        /// Channel array offset.
        IPC_CHANNELS: u32 = 0x08, unordered;
        /// Total channel count.
        NUM_IPC_CHANNELS: u32 = 0x0c, unordered;
        /// Application processor channels.
        IPC_AP_MAX: u32 = 0x18, unordered;
        /// Consumer pointer offset.
        LOG_BUF_REAR: u32 = 0x34, unordered;
        /// Producer pointer offset.
        LOG_BUF_FRONT: u32 = 0x38, unordered;
        /// Trace ring offset.
        LOG_DATA: u32 = 0x3c, unordered;
        /// Trace record size.
        LOG_ENTRY_SIZE: u32 = 0x40, unordered;
        /// Trace ring entries.
        LOG_ENTRY_LEN: u32 = 0x44, unordered;
        /// Preemption log consumer pointer offset.
        PREEMPT_LOG_BUF_REAR: u32 = 0xa8, unordered;
        /// Preemption log producer pointer offset.
        PREEMPT_LOG_BUF_FRONT: u32 = 0xac, unordered;
        /// Preemption log ring offset.
        PREEMPT_LOG_DATA: u32 = 0xb0, unordered;
        /// Preemption log ring entries. Both rings use LOG_ENTRY_SIZE.
        PREEMPT_LOG_ENTRY_LEN: u32 = 0xb4, unordered;
        /// Frequency and voltage map offset.
        FVMAP: u32 = 0xb8, unordered;
    }
}
hw::regs! {
    /// One 72-byte firmware channel.
    pub map CHANNEL {
        /// Doorbell number.
        ID: u32 = 0x00, unordered;
        /// Channel type.
        TYPE: u32 = 0x0c, unordered;
        /// Firmware dequeue pointer offset.
        RX_REAR: u32 = 0x10, unordered;
        /// Host enqueue pointer offset.
        RX_FRONT: u32 = 0x14, unordered;
        /// Host command ring.
        RX_BASE: u32 = 0x18, unordered;
        /// Indirect data offset.
        RX_INDR_BUF: u32 = 0x1c, unordered;
        /// Indirect data size.
        RX_INDR_BUF_SIZE: u32 = 0x24, unordered;
        /// Host dequeue pointer offset.
        TX_REAR: u32 = 0x28, unordered;
        /// Firmware enqueue pointer offset.
        TX_FRONT: u32 = 0x2c, unordered;
        /// Firmware response ring.
        TX_BASE: u32 = 0x30, unordered;
        /// Entries per ring.
        Q_LEN: u32 = 0x34, unordered;
        /// Message size in bytes.
        Q_ELEM_SIZE: u32 = 0x38, unordered;
        /// Polling flag.
        AP_POLL: u32 = 0x44, unordered;
    }
}
hw::regs! {
    /// One firmware plugin.
    pub map PLUGIN {
        /// Operations offset.
        PLUGIN_OPS: u32 = 0x0c, unordered;
        /// Attached flag.
        IS_ATTACHED: u32 = 0x20, unordered;
        /// Plugin name offset.
        FW_NAME: u32 = 0x2c, unordered;
    }
}
hw::regs! {
    /// Plugin operations.
    pub map OPS {
        /// Last word of the expanded version string.
        BUILD_VERSION_LAST: u32 = 0x3c, unordered;
        /// Major and minor versions.
        BUILD_INFO: u32 = 0x40, unordered;
        /// Exported buffer chain.
        BUFFERS: u32 = 0x44, unordered;
    }
}
hw::regs! {
    /// One exported buffer descriptor.
    pub map BUFFER {
        /// Buffer length.
        SIZE: u32 = 0x00, unordered;
        /// Buffer start.
        ADDRESS: u32 = 0x04, unordered;
        /// Next descriptor or zero.
        NEXT: u32 = 0x08, unordered;
        /// Fixed-size buffer name.
        NAME: u32 = 0x0c, array(3, 4), unordered;
    }
}

//! Mailbox and shared memory. linux: qcom-cpucp-mbox.c,
//! arm_scmi/shmem.c.
hw::regs! {
    /// Doorbells to the processor (`tx`).
    pub map TX {
        /// Upper half of a 64-bit command. The write rings.
        COMMAND: u32 = 0x104, array(8, 8);
    }
}
hw::regs! {
    /// Doorbells from the processor (`rx`), a bit for each channel.
    pub map RX {
        /// Command of a channel.
        DATA: u64 = 0x100, array(8, 8), unordered;
        /// Channels that the interrupt covers.
        MAP: u64 = 0x4000, unordered;
        /// Channels that rang.
        STATUS: u64 = 0x4400, unordered;
        /// Write one to clear.
        CLEAR: u64 = 0x4800, unordered;
        /// Channels that interrupt.
        ENABLE: u64 = 0x4c00, unordered;
    }
}
hw::regs! {
    /// One SCMI channel in shared memory.
    pub map SHMEM {
        /// Owner and error, see [`scmi::shmem`].
        CHANNEL: u32 = 0x4, unordered;
        /// Interrupt request.
        FLAGS: u32 = 0x10, unordered;
        /// Bytes of header and payload.
        LENGTH: u32 = 0x14, unordered;
        /// Message header.
        HEADER: u32 = 0x18, unordered;
        /// Payload.
        PAYLOAD: u32 = 0x1c, array(121, 4), unordered;
    }
}

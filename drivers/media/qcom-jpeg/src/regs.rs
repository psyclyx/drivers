//! The registers that the kernel touches. The image pipeline behind them is
//! programmed by command streams of the camera user space and has no
//! description in the open sources.
hw::regs! {
    /// Linux `cam_jpeg_enc_780_hw_info_ver_4_2_0.h`.
    pub map ENCODER {
        /// Hardware version.
        ENC_VERSION: u32 = 0x000, unordered;
        /// Block reset.
        ENC_RESET: u32 = 0x008, unordered;
        /// Core configuration, bit 7 enables the scaler.
        ENC_CORE_CFG: u32 = 0x00c, unordered;
        /// Start and stop.
        ENC_COMMAND: u32 = 0x010;
        /// Enabled interrupts.
        ENC_IRQ_MASK: u32 = 0x018, unordered;
        /// Interrupt acknowledgment.
        ENC_IRQ_CLEAR: u32 = 0x01c, unordered;
        /// Pending interrupts.
        ENC_IRQ_STATUS: u32 = 0x020, unordered;
        /// Bytes of the finished stream.
        ENC_SIZE: u32 = 0x180, unordered;
        /// Programmed by user space before the start.
        ENC_PIPELINE: u32 = 0x184, region, unordered;
    }
}
hw::regs! {
    /// Linux `cam_jpeg_dma_780_hw_info_ver_4_2_0.h`.
    pub map DMA {
        /// Hardware version.
        DMA_VERSION: u32 = 0x000, unordered;
        /// Block reset.
        DMA_RESET: u32 = 0x008, unordered;
        /// Enabled interrupts.
        DMA_IRQ_MASK: u32 = 0x00c, unordered;
        /// Pending interrupts.
        DMA_IRQ_STATUS: u32 = 0x010, unordered;
        /// Interrupt acknowledgment.
        DMA_IRQ_CLEAR: u32 = 0x014, unordered;
        /// Core configuration, bit 4 enables the scaler.
        DMA_CORE_CFG: u32 = 0x018, unordered;
        /// Start and stop.
        DMA_COMMAND: u32 = 0x01c;
        /// Programmed by user space before the start.
        DMA_PIPELINE: u32 = 0x020, region, unordered;
    }
}

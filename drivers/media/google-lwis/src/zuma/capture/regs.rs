//! Relative to a CSIS_CORE subwindow. The caller supplies the block
//! and subwindow origin. Linux supplies these as interrupt metadata in
//! `zuma-isp-event-info.dtsi` rather than register macros.
//! Native RAW10 programming follows Linux `zumapro-ispfe.c`
//! (ispfe_start_streaming, ispfe_loch_up, ispfe_arm, ispfe_loch_down).
//! All status and overflow registers use W1C semantics.
hw::regs! {
    /// Google CSIS core interrupts and image WDMA.
    pub map CSIS_CORE {
        /// Front-end mode selection.
        FE_HW_MODE_CFG0: u32 = 0x008;
        /// Front-end operating mode.
        FE_HW_MODE_CFG2: u32 = 0x010;
        /// Channel summary W1C bits, writers 0..27 and readers 28..29.
        CMN: u32 = 0x08c;
        /// Channel summary enables.
        CMN_MASK: u32 = 0x094;
        /// Enable the selected logical channels.
        CORE_LOCH_EN_SET: u32 = 0x0a0;
        /// Disable the selected logical channels.
        CORE_LOCH_EN_CLR: u32 = 0x0a4;
        /// Reset the selected frame counters.
        CORE_FRAME_ID_CLR: u32 = 0x0b0;
        /// Elastic buffer full, W1C.
        EBUF: u32 = 0x110;
        /// Repeated elastic buffer full event, W1C.
        EBUF_OVER: u32 = 0x114;
        /// Elastic buffer interrupt enable.
        EBUF_MASK: u32 = 0x11c;
        /// Write channel abort status, W1C.
        WRITE_ABORT: u32 = 0x404, array(28,0x400);
        /// Write channel abort overflow, W1C.
        WRITE_ABORT_OVER: u32 = 0x408, array(28,0x400);
        /// Write channel abort enables.
        WRITE_ABORT_MASK: u32 = 0x410, array(28,0x400);
        /// WDMA context enable on image writers.
        LOCH_WDMA_CTX_EN: u32 = 0x418, array(7,0x400);
        /// Commit a destination and enable WDMA.
        LOCH_WDMA_CFG_EN: u32 = 0x41c, array(7,0x400);
        /// Write channel processing status, W1C.
        WRITE_PROC: u32 = 0x424, array(28,0x400);
        /// Write channel processing overflow, W1C.
        WRITE_PROC_OVER: u32 = 0x428, array(28,0x400);
        /// Image writer processing events to generate before masking.
        LOCH_PROC_IER: u32 = 0x42c, array(7,0x400);
        /// Write channel processing enables.
        WRITE_PROC_MASK: u32 = 0x430, array(28,0x400);
        /// Write channel error status, W1C.
        WRITE_ERR: u32 = 0x438, array(28,0x400);
        /// Write channel error overflow, W1C.
        WRITE_ERR_OVER: u32 = 0x43c, array(28,0x400);
        /// Write channel error enables.
        WRITE_ERR_MASK: u32 = 0x444, array(28,0x400);
        /// Write channel mute status, W1C.
        WRITE_MUTE: u32 = 0x44c, array(28,0x400);
        /// Write channel mute overflow, W1C.
        WRITE_MUTE_OVER: u32 = 0x450, array(28,0x400);
        /// Write channel mute enables.
        WRITE_MUTE_MASK: u32 = 0x458, array(28,0x400);
        /// Frame start slot mask.
        LOCH_BATCH_MSK_SOF: u32 = 0x460, array(7,0x400);
        /// Frame end slot mask.
        LOCH_BATCH_MSK_EOF: u32 = 0x464, array(7,0x400);
        /// DMA slot mask.
        LOCH_BATCH_MSK_DMA: u32 = 0x46c, array(7,0x400);
        /// Frame slot mask.
        LOCH_BATCH_MSK_FRAME: u32 = 0x470, array(7,0x400);
        /// Received width and height including transmitted margins.
        LOCH_ISP_RESOL: u32 = 0x474, array(7,0x400);
        /// Batching control.
        LOCH_BATCH_CTL: u32 = 0x488, array(7,0x400);
        /// Receiver link and input pixel format.
        LOCH_CTL: u32 = 0x48c, array(7,0x400);
        /// Image WDMA enable.
        LOCH_WDMA_EN: u32 = 0x540, array(7,0x400);
        /// Image WDMA crop control.
        LOCH_WDMA_CROP_EN: u32 = 0x544, array(7,0x400);
        /// Memory representation.
        LOCH_WDMA_MEM_FORMAT: u32 = 0x550, array(7,0x400);
        /// Bytes between successive lines.
        LOCH_WDMA_STRIDE: u32 = 0x554, array(7,0x400);
        /// Low dword of the byte address.
        LOCH_WDMA_BASE_LSB: u32 = 0x5c0, array(7,0x400);
        /// High dword of the byte address.
        LOCH_WDMA_BASE_MSB: u32 = 0x5c4, array(7,0x400);
        /// Read channel abort status, W1C.
        READ_ABORT: u32 = 0x7430, array(2,0x400);
        /// Read channel abort overflow, W1C.
        READ_ABORT_OVER: u32 = 0x7434, array(2,0x400);
        /// Read channel abort enables.
        READ_ABORT_MASK: u32 = 0x743c, array(2,0x400);
        /// Read channel processing status, W1C.
        READ_PROC: u32 = 0x744c, array(2,0x400);
        /// Read channel processing overflow, W1C.
        READ_PROC_OVER: u32 = 0x7450, array(2,0x400);
        /// Read channel processing enables.
        READ_PROC_MASK: u32 = 0x7458, array(2,0x400);
        /// Read channel error status, W1C.
        READ_ERR: u32 = 0x7460, array(2,0x400);
        /// Read channel error overflow, W1C.
        READ_ERR_OVER: u32 = 0x7464, array(2,0x400);
        /// Read channel error enables.
        READ_ERR_MASK: u32 = 0x746c, array(2,0x400);
    }
}

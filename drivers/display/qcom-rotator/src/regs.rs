//! MDSS and VBIF offsets from sde_rotator_r3_hwio.h and sde_rotator_hwio.h.
hw::regs! {
    /// Rotator windows relative to the MDSS aperture.
    pub map MDSS {
        /// Display system revision.
        MDSS_HW_VERSION: u32 = 0x000, unordered;
        /// Force the rotator's fetch and writeback clocks during XIN drain.
        MDP_CLK_CTRL:u32=0x01008,unordered;
        /// Core revision.
        ROTTOP_HW_VERSION: u32 = 0xa8800, unordered;
        /// Core clock force.
        ROTTOP_CLK_CTRL: u32 = 0xa8810, unordered;
        /// Core clock activity.
        ROTTOP_CLK_STATUS: u32 = 0xa8814, unordered;
        /// Software override for a full rotator reset.
        ROTTOP_SW_RESET_OVERRIDE: u32 = 0xa8828, unordered;
        /// Direct completion unmask.
        ROTTOP_INTR_EN: u32 = 0xa8830, unordered;
        /// Direct completion latch.
        ROTTOP_INTR_STATUS: u32 = 0xa8834, unordered;
        /// Direct interrupt acknowledgement.
        ROTTOP_INTR_CLEAR: u32 = 0xa8838, unordered;
        /// Launch or external trigger selection.
        ROTTOP_START_CTRL: u32 = 0xa8840;
        /// Busy and data path fault.
        ROTTOP_STATUS: u32 = 0xa8844, unordered;
        /// Enable, rotation and stream buffer state.
        ROTTOP_OP_MODE: u32 = 0xa8848, unordered;
        /// Vertical and horizontal decimation.
        ROTTOP_DNSC: u32 = 0xa884c, unordered;
        /// Arm the next per-queue counter update.
        ROT_CNTR_CTRL: u32 = 0xa8860, unordered;
        /// Hardware completion counters.
        ROT_CNTR: u32 = 0xa8864, array(2,4), unordered;
        /// Crop width and height.
        SSPP_SRC_SIZE: u32 = 0xa8900, unordered;
        /// Image size slot, reserved on R3.
        SSPP_SRC_IMG_SIZE: u32 = 0xa8904, unordered;
        /// Source crop origin.
        SSPP_SRC_XY: u32 = 0xa8908, unordered;
        /// Forwarded crop size.
        SSPP_OUT_SIZE: u32 = 0xa890c, unordered;
        /// Forwarded crop origin.
        SSPP_OUT_XY: u32 = 0xa8910, unordered;
        /// Color, chroma and metadata plane addresses.
        SSPP_SRC_ADDR: u32 = 0xa8914, array(4,4), unordered;
        /// Packed plane pitches.
        SSPP_SRC_YSTRIDE: u32 = 0xa8924, array(2,4), unordered;
        /// Tile size override.
        SSPP_TILE_FRAME_SIZE: u32 = 0xa892c, unordered;
        /// Fetch format.
        SSPP_SRC_FORMAT: u32 = 0xa8930, unordered;
        /// Component lane selectors.
        SSPP_SRC_UNPACK_PATTERN: u32 = 0xa8934, unordered;
        /// Reflection, pixel extension and decompression.
        SSPP_SRC_OP_MODE: u32 = 0xa8938, unordered;
        /// Timestamp fill color.
        SSPP_SRC_CONSTANT_COLOR: u32 = 0xa893c, unordered;
        /// Metadata and bank addressing.
        SSPP_UBWC_STATIC_CTRL: u32 = 0xa8944, unordered;
        /// Block size and DRAM bank.
        SSPP_FETCH_CONFIG: u32 = 0xa8948, unordered;
        /// Danger thresholds.
        SSPP_DANGER_LUT: u32 = 0xa8960, unordered;
        /// Safe thresholds.
        SSPP_SAFE_LUT: u32 = 0xa8964, unordered;
        /// Base request priority.
        SSPP_CREQ_LUT: u32 = 0xa8968, unordered;
        /// Source address domain.
        SSPP_SRC_ADDR_SW_STATUS: u32 = 0xa8970, unordered;
        /// Request LUT low and high words.
        SSPP_CREQ_LUT_0: u32 = 0xa8974, array(2,4), unordered;
        /// Cache data prefetch.
        SSPP_CDP_CNTL: u32 = 0xa8a34, unordered;
        /// UBWC decode faults.
        SSPP_UBWC_ERROR_STATUS: u32 = 0xa8a38, unordered;
        /// Reset sentinel.
        SSPP_TPG_RGB_MAPPING: u32 = 0xa8aa4, unordered;
        /// Software completion counters.
        SSPP_TPG_PATTERN_GEN_INIT_VAL: u32 = 0xa8aa8, unordered;
        /// Packing format.
        WB_DST_FORMAT: u32 = 0xa8b00, unordered;
        /// Compression control.
        WB_DST_OP_MODE: u32 = 0xa8b04, unordered;
        /// Component lane selectors.
        WB_DST_PACK_PATTERN: u32 = 0xa8b08, unordered;
        /// Destination color and metadata addresses.
        WB_DST_ADDR: u32 = 0xa8b0c, array(4,4), unordered;
        /// Packed pitches.
        WB_DST_YSTRIDE: u32 = 0xa8b1c, array(2,4), unordered;
        /// Writeback bytes per reference clock.
        WB_TRAFFIC_SHAPER_WR_CLIENT: u32 = 0xa8b40, unordered;
        /// Bank and partial-write behavior.
        WB_DST_WRITE_CONFIG: u32 = 0xa8b48, unordered;
        /// Write rectangle dimensions.
        WB_OUT_SIZE: u32 = 0xa8b74, unordered;
        /// Filler value for alpha-free layouts.
        WB_DST_ALPHA_X_VALUE: u32 = 0xa8b78, unordered;
        /// Danger thresholds.
        WB_DANGER_LUT: u32 = 0xa8b84, unordered;
        /// Safe thresholds.
        WB_SAFE_LUT: u32 = 0xa8b88, unordered;
        /// Cache slice and writeback policy.
        WB_SYS_CACHE_MODE: u32 = 0xa8b94, unordered;
        /// Request LUT low and high words.
        WB_CREQ_LUT_0: u32 = 0xa8b98, array(2,4), unordered;
        /// Compression and bank controls.
        WB_UBWC_STATIC_CTRL: u32 = 0xa8c44, unordered;
        /// Stream buffer status by plane.
        WB_SBUF_STATUS: u32 = 0xa8c48, array(2,4), unordered;
        /// Destination address domain.
        WB_DST_ADDR_SW_STATUS: u32 = 0xa8db0, unordered;
        /// Write prefetch.
        WB_CDP_CNTL: u32 = 0xa8db4, unordered;
        /// Writeback status.
        WB_STATUS: u32 = 0xa8db8, unordered;
        /// UBWC encode fault.
        WB_UBWC_ERROR_STATUS: u32 = 0xa8dbc, unordered;
        /// Backing image dimensions.
        WB_OUT_IMG_SIZE: u32 = 0xa8dc0, unordered;
        /// Destination origin.
        WB_OUT_XY: u32 = 0xa8dc4, unordered;
        /// Two banks of eight 128-dword command segments.
        REGDMA_CMD_RAM: u32 = 0xa8e00, array(2048,4), unordered;
        /// Register DMA hardware revision.
        REGDMA_VERSION: u32 = 0xaae00, unordered;
        /// Enable and halt.
        REGDMA_OP_MODE: u32 = 0xaae04, unordered;
        /// Queue high or low command descriptor.
        REGDMA_QUEUE_SUBMIT: u32 = 0xaae10, array(2,8);
        /// Queue high or low state.
        REGDMA_QUEUE_STATUS: u32 = 0xaae14, array(2,8), unordered;
        /// Queue and command interrupt status.
        REGDMA_INT_STATUS: u32 = 0xaae50, unordered;
        /// Queue and command interrupt enable.
        REGDMA_INT_EN: u32 = 0xaae54, unordered;
        /// Write-one-to-clear interrupt status.
        REGDMA_INT_CLEAR: u32 = 0xaae58, unordered;
        /// Command block activity.
        REGDMA_BLOCK_STATUS: u32 = 0xaae5c, unordered;
        /// Offset of the offending command.
        REGDMA_INVALID_CMD_RAM_OFFSET: u32 = 0xaae60, unordered;
        /// Internal sequencer status.
        REGDMA_FSM_STATE: u32 = 0xaae64, unordered;
    }
}

hw::regs! {
    /// Video bus interface in a separate aperture.
    pub map VBIF {
        /// Global clock override.
        VBIF_CLKON: u32 = 0x004, unordered;
        /// Per-client clock override.
        VBIF_CLK_FORCE_CTRL0: u32 = 0x008, unordered;
        /// Dedicated VBIF force controls.
        VBIF_CLK_FORCE_CTRL1: u32 = 0x00c, unordered;
        /// Four-priority XIN mapping.
        VBIF_QOS_REMAP: u32 = 0x020, array(4,4), unordered;
        /// Write gathering enable.
        VBIF_WRITE_GATHER_EN: u32 = 0x0ac, unordered;
        /// Read request limits, four clients per word.
        VBIF_RD_LIM_CONF: u32 = 0x0b0, array(4,4), unordered;
        /// Write request limits, four clients per word.
        VBIF_WR_LIM_CONF: u32 = 0x0c0, array(4,4), unordered;
        /// AXI memory type, eight clients per word.
        VBIF_OUT_AXI_AMEMTYPE_CONF: u32 = 0x160, array(2,4), unordered;
        /// Pending transaction error.
        VBIF_XIN_PND_ERR: u32 = 0x190, unordered;
        /// Source transaction error.
        VBIF_XIN_SRC_ERR: u32 = 0x194, unordered;
        /// Transaction error clear.
        VBIF_XIN_CLR_ERR: u32 = 0x19c, unordered;
        /// Request halt per client.
        VBIF_XIN_HALT_CTRL0: u32 = 0x200, unordered;
        /// Halt acknowledgement.
        VBIF_XIN_HALT_CTRL1: u32 = 0x204, unordered;
        /// Read priority remap, two words per priority.
        VBIF_QOS_RP_REMAP: u32 = 0x550, array(16,4), unordered;
        /// Level remap, two words per priority.
        VBIF_QOS_LVL_REMAP: u32 = 0x590, array(16,4), unordered;
    }
}

hw::flags! {
    /// Register DMA completion and error interrupts.
    pub struct Interrupts(u32) {
        /// Even high-priority descriptor.
        HIGH0=0,"HIGH0";
        /// Odd high-priority descriptor.
        HIGH1=1,"HIGH1";
        /// Third high-priority source.
        HIGH2=2,"HIGH2";
        /// Even low-priority descriptor.
        LOW0=8,"LOW0";
        /// Odd low-priority descriptor.
        LOW1=9,"LOW1";
        /// Third low-priority source.
        LOW2=10,"LOW2";
        /// Invalid command.
        INVALID=16,"INVALID";
        /// Incomplete command.
        INCOMPLETE=17,"INCOMPLETE";
        /// Invalid descriptor.
        DESCRIPTOR=18,"DESCRIPTOR";
        /// Sequencer watchdog.
        WATCHDOG=19,"WATCHDOG";
    }
}

/// Both queue completion masks and all errors.
pub const INTERRUPTS: u32 = 0x000f_0707;
/// Register DMA errors.
pub const ERRORS: u32 = 0x000f_0000;
/// Minimum mapped MDSS length in bytes.
pub const MDSS_BYTES: usize = REGDMA_FSM_STATE.offset + 4;
/// Minimum mapped VBIF length in bytes.
pub const VBIF_BYTES: usize = VBIF_QOS_LVL_REMAP.offset + 64;

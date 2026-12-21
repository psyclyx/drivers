//! Interrupt registers published in Google's `zuma-isp-event-info.dtsi`.
//! Offsets are relative to the named IP apertures. Software sees
//! status and overflow flags as write-one-to-clear unless a distinct
//! clear port is supplied. Masks are active high except GTNR_ALIGN FRAME.

/// Bayer and phase-detection frame controllers and LMP.
pub mod front {
    hw::regs! {
        /// Bayer and phase-detection frame controllers and LMP.
        pub map ISP_FE {
            /// Bayer controller status and acknowledgement.
            FC_BAYER_STATUS: u32 = 0x31300, array(5,0x2000);
            /// Bayer controller repeated status.
            FC_BAYER_OVERFLOW: u32 = 0x31304, array(5,0x2000);
            /// Bayer controller enable mask.
            FC_BAYER_MASK: u32 = 0x3130c, array(5,0x2000);
            /// Phase-detection controller status and acknowledgement.
            FC_PDAF_STATUS: u32 = 0x3b300, array(4,0x1000);
            /// Phase-detection controller repeated status.
            FC_PDAF_OVERFLOW: u32 = 0x3b304, array(4,0x1000);
            /// Phase-detection controller enable mask.
            FC_PDAF_MASK: u32 = 0x3b30c, array(4,0x1000);
            /// Bayer metrics and output status and acknowledgement.
            LMP_BAYER_STATUS: u32 = 0x50058, array(5,0x30);
            /// Bayer metrics and output repeated status.
            LMP_BAYER_OVERFLOW: u32 = 0x5005c, array(5,0x30);
            /// Bayer metrics and output enable mask.
            LMP_BAYER_MASK: u32 = 0x50060, array(5,0x30);
            /// Phase-detection engine status and acknowledgement.
            LMP_PDAF_STATUS: u32 = 0x50148, array(4,0x18);
            /// Phase-detection engine repeated status.
            LMP_PDAF_OVERFLOW: u32 = 0x5014c, array(4,0x18);
            /// Phase-detection engine enable mask.
            LMP_PDAF_MASK: u32 = 0x50150, array(4,0x18);
            /// Shared LMP diagnostics enable mask.
            LMP_DEBUG_MASK: u32 = 0x501a8;
            /// Shared LMP diagnostics status and acknowledgement.
            LMP_DEBUG_STATUS: u32 = 0x501ac;
        }
    }
}
/// ISP front-end command DMA.
pub mod pdma {
    hw::regs! {
        /// ISP front-end command DMA.
        pub map PDMA {
            /// Command progress status and acknowledgement.
            EVENT_STATUS: u32 = 0x020, array(5,0x1000);
            /// Command progress repeated status.
            EVENT_OVERFLOW: u32 = 0x024, array(5,0x1000);
            /// Command progress enable mask.
            EVENT_MASK: u32 = 0x02c, array(5,0x1000);
            /// Command faults status and acknowledgement.
            ERROR_STATUS: u32 = 0x034, array(5,0x1000);
            /// Command faults repeated status.
            ERROR_OVERFLOW: u32 = 0x038, array(5,0x1000);
            /// Command faults enable mask.
            ERROR_MASK: u32 = 0x040, array(5,0x1000);
        }
    }
}
/// Front-end PDMA wrapper.
pub mod wrapper {
    hw::regs! {
        /// Front-end PDMA wrapper.
        pub map PDMA_WRAP {
            /// Context reset status and acknowledgement.
            RESET_STATUS: u32 = 0x180, array(5,0x100);
            /// Context reset repeated status.
            RESET_OVERFLOW: u32 = 0x184, array(5,0x100);
            /// Context reset enable mask.
            RESET_MASK: u32 = 0x18c, array(5,0x100);
        }
    }
}
/// Scaler, command DMA and access faults.
pub mod gse {
    hw::regs! {
        /// Scaler, command DMA and access faults.
        pub map GSE {
            /// Scaling and writeback status and acknowledgement.
            IMAGE_STATUS: u32 = 0x100;
            /// Scaling and writeback repeated status.
            IMAGE_OVERFLOW: u32 = 0x104;
            /// Scaling and writeback enable mask.
            IMAGE_MASK: u32 = 0x10c;
            /// Secure traffic status and acknowledgement.
            SECURITY_STATUS: u32 = 0x3008;
            /// Secure traffic repeated status.
            SECURITY_OVERFLOW: u32 = 0x300c;
            /// Secure traffic enable mask.
            SECURITY_MASK: u32 = 0x3014;
            /// Command progress status and acknowledgement.
            PDMA_STATUS: u32 = 0x4020;
            /// Command progress repeated status.
            PDMA_OVERFLOW: u32 = 0x4024;
            /// Command progress enable mask.
            PDMA_MASK: u32 = 0x402c;
            /// Command faults status and acknowledgement.
            PDMA_ERR_STATUS: u32 = 0x4034;
            /// Command faults repeated status.
            PDMA_ERR_OVERFLOW: u32 = 0x4038;
            /// Command faults enable mask.
            PDMA_ERR_MASK: u32 = 0x4040;
            /// Command DMA reset status and acknowledgement.
            PDMA_RSTCTL_STATUS: u32 = 0x4980;
            /// Command DMA reset repeated status.
            PDMA_RSTCTL_OVERFLOW: u32 = 0x4984;
            /// Command DMA reset enable mask.
            PDMA_RSTCTL_MASK: u32 = 0x498c;
            /// ISP reset status and acknowledgement.
            ISP_RSTCTL_STATUS: u32 = 0x5080;
            /// ISP reset repeated status.
            ISP_RSTCTL_OVERFLOW: u32 = 0x5084;
            /// ISP reset enable mask.
            ISP_RSTCTL_MASK: u32 = 0x508c;
            /// CSR bus faults status and acknowledgement.
            CSR_BUS_WRAP_STATUS: u32 = 0x70a0;
            /// CSR bus faults repeated status.
            CSR_BUS_WRAP_OVERFLOW: u32 = 0x70a4;
            /// CSR bus faults enable mask.
            CSR_BUS_WRAP_MASK: u32 = 0x70ac;
        }
    }
}
/// Temporal alignment.
pub mod align {
    hw::regs! {
        /// Temporal alignment.
        pub map GTNR_ALIGN {
            /// Alignment status and acknowledgement.
            FRAME_STATUS: u32 = 0x040;
            /// Alignment active-low mask.
            FRAME_MASK: u32 = 0x044;
            /// Output mute status.
            MUTE_STATUS: u32 = 0x0c0;
            /// Output mute enable mask.
            MUTE_MASK: u32 = 0x0c4;
            /// Output mute acknowledgement.
            MUTE_CLEAR: u32 = 0x0c8;
            /// Access faults status.
            SECURITY_STATUS: u32 = 0x0cc;
            /// Access faults enable mask.
            SECURITY_MASK: u32 = 0x0d0;
            /// Access faults acknowledgement.
            SECURITY_CLEAR: u32 = 0x0d4;
        }
    }
}
/// Common queue, path and auxiliary banks.
pub mod queue {
    hw::regs! {
        /// Common queue, path and auxiliary banks.
        pub map PIPELINE {
            /// Command queue enable mask.
            COMMAND_MASK: u32 = 0x4f4;
            /// Command queue status.
            COMMAND_STATUS: u32 = 0x4f8;
            /// Command queue acknowledgement.
            COMMAND_CLEAR: u32 = 0x4fc;
            /// Processing and frame enable mask.
            PIPELINE_MASK: u32 = 0x804;
            /// Processing and frame status.
            PIPELINE_STATUS: u32 = 0x808;
            /// Processing and frame acknowledgement.
            PIPELINE_CLEAR: u32 = 0x80c;
            /// Auxiliary enable mask.
            AUXILIARY_MASK: u32 = 0x814;
            /// Auxiliary status.
            AUXILIARY_STATUS: u32 = 0x818;
            /// Auxiliary acknowledgement.
            AUXILIARY_CLEAR: u32 = 0x81c;
        }
    }
}
/// Local motion estimation.
pub mod motion {
    hw::regs! {
        /// Local motion estimation.
        pub map LME {
            /// Motion estimation enable mask.
            LME_MASK: u32 = 0x8f08;
            /// Motion estimation status.
            LME_STATUS: u32 = 0x8f0c;
            /// Motion estimation acknowledgement.
            LME_CLEAR: u32 = 0x8f10;
        }
    }
}

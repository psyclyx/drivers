//! BAM register windows shared by the NDP and enhanced variants.
//!
//! linux: drivers/dma/qcom/bam_dma.c, bam_v1_4_reg_info,
//! bam_v1_7_reg_info and bam_v2_0_reg_info. The upper address and
//! per-EE attribute windows are in drivers/platform/msm/sps/bam.c.
use crate::{Error, Result};
use hw::{Mmio, Reg, bits::Register, mmio::Access, regmap::RegMap};

/// Maximum system pipes. Bit 31 is reserved for the global interrupt.
pub const PIPES: usize = 31;
/// Bytes between pipe contexts.
pub const PIPE_STRIDE: usize = 0x1000;

hw::bitfield! {
    /// BAM_CTRL.
    pub struct Control(u32){
        SW_RST:[0],EN:[1],EN_ACCUM:[4],DESC_CACHE_SEL:[13..15],
        CACHED_DESC_STORE:[15],IBC_DISABLE:[16],LOCAL_CLK_GATING:[17..19],
        CACHE_MISS_ERR_RESP_EN:[19],MESS_ONLY_CANCEL_WB:[20],
    }
}
hw::bitfield! {
    /// BAM_REVISION.
    pub struct Revision(u32){
        VERSION:[0..8],NUM_EES:[8..12],CE_BUFFER_SIZE:[12..14],AXI_ACTIVE:[14],
        USE_VMIDMT:[15],SECURED:[16],CMD_DESC_EN:[23],
    }
}
hw::bitfield! {
    /// BAM_NUM_PIPES.
    pub struct Count(u32){
        NUM_PIPES:[0..8],DATA_ADDR_BUS_WIDTH:[14..16],
    }
}
hw::bitfield! {
    /// P_CTRL.
    pub struct PipeControl(u32){
        EN:[1],DIRECTION:[3],SYS_STRM:[4],SYS_MODE:[5],AUTO_EOB:[6],
        PREFETCH_LIMIT:[9..11],WRITE_NWD:[11],LOCK_GROUP:[16..21],
    }
}
hw::bitfield! {
    /// P_IRQ_STTS, P_IRQ_EN and P_IRQ_CLR.
    pub struct PipeIrq(u32){
        PRCSD_DESC:[0],TIMER:[1],WAKE:[2],OUT_OF_DESC:[3],ERR:[4],
        TRNSFR_END:[5],PIPE_RST_ERR:[6],HRESP_ERR:[7],
    }
}
hw::bitfield! {
    /// P_HALT.
    pub struct Halt(u32){
        HALT:[0],PROD_HALTED:[1],LAST_DESC_ZLT:[2],PIPE_EMPTY:[3],
    }
}
hw::bitfield! {
    /// Descriptor byte offset for the current ring cursor.
    pub struct Offset(u32){DESC:[0..16],DATA:[16..32]}
}

/// The registers whose placement varies by BAM generation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layout {
    /// NDP BAM from v1.4, including the v1.6 extended address variant.
    V1_4,
    /// Enhanced BAM with sixteen execution environment windows.
    V1_7,
    /// Enhanced BAM with the first pipe at 0xc000.
    V2_0,
}

/// BAM identification and execution-environment offsets.
#[derive(Clone, Copy, Debug)]
pub struct Environment {
    /// Silicon identity and features.
    pub revision: Reg<Revision>,
    /// Number of pipes and address size.
    pub count: Reg<Count>,
    /// Masked interrupt sources.
    pub sources: Reg<u32>,
    /// Interrupt enables for this EE.
    pub mask: Reg<u32>,
    /// Security grant bitmap and global enable.
    pub attr: Reg<u32>,
}
/// One indexed pipe window.
#[derive(Clone, Copy, Debug)]
pub struct Channel {
    /// System settings and enable.
    pub ctrl: Reg<PipeControl>,
    /// Reset pulse.
    pub rst: Reg<u32>,
    /// Pause control and status.
    pub halt: Reg<Halt>,
    /// Interrupt sources.
    pub status: Reg<PipeIrq>,
    /// Interrupt acknowledgement.
    pub clear: Reg<PipeIrq>,
    /// Interrupt mask.
    pub enable: Reg<PipeIrq>,
    /// Device byte offset.
    pub cursor: Reg<Offset>,
    /// Host byte offset.
    pub event: Reg<Offset>,
    /// Descriptor ring address.
    pub base: Reg<u32>,
    /// Descriptor ring length.
    pub sizes: Reg<u32>,
    /// Event threshold.
    pub threshold: Reg<u32>,
    /// Descriptor ring address extension.
    pub high: Reg<u32>,
}
macro_rules! layout {
    ($mod:ident, $title:literal,$rev:expr,$count:expr,$ee:expr,$stride:expr,$n:expr,$pipe:expr) => {
        #[doc=$title]
        pub mod $mod {
            use super::{
                Channel, Control, Count, Environment, Halt, Offset, PIPE_STRIDE, PIPES,
                PipeControl, PipeIrq, Revision,
            };
            hw::regs! {
                #[doc=$title]
                pub map BAM{
                    /// Reset and controller enable.
                    CTRL:Control=0x0,unordered;
                    /// Descriptor accumulation threshold.
                    DESC_CNT_TRSHLD:u32=0x08,unordered;
                    /// Controller interrupt status.
                    IRQ_STTS:u32=0x14,unordered;
                    /// W1C controller interrupts.
                    IRQ_CLR:u32=0x18,unordered;
                    /// Global interrupt enables.
                    IRQ_EN:u32=0x1c,unordered;
                    /// Workarounds and command support.
                    CNFG_BITS:u32=0x7c,unordered;
                    /// Generation and feature flags.
                    REVISION:Revision=$rev,unordered;
                    /// Count and address width.
                    NUM_PIPES:Count=$count,unordered;
                    /// EE sources.
                    IRQ_SRCS_EE:u32=$ee,array($n,$stride),unordered;
                    /// EE mask.
                    IRQ_SRCS_MSK_EE:u32=$ee+4,array($n,$stride),unordered;
                    /// EE security grant.
                    PIPE_ATTR_EE:u32=$ee+12,array($n,$stride),unordered;
                    /// Pipe control.
                    P_CTRL:PipeControl=$pipe,array(PIPES,PIPE_STRIDE),unordered;
                    /// Pipe reset.
                    P_RST:u32=$pipe+4,array(PIPES,PIPE_STRIDE),unordered;
                    /// Pipe pause and status.
                    P_HALT:Halt=$pipe+8,array(PIPES,PIPE_STRIDE),unordered;
                    /// Pipe interrupts.
                    P_IRQ_STTS:PipeIrq=$pipe+0x10,array(PIPES,PIPE_STRIDE),unordered;
                    /// W1C pipe interrupts.
                    P_IRQ_CLR:PipeIrq=$pipe+0x14,array(PIPES,PIPE_STRIDE),unordered;
                    /// Pipe interrupt enables.
                    P_IRQ_EN:PipeIrq=$pipe+0x18,array(PIPES,PIPE_STRIDE),unordered;
                    /// Software-visible completion offset in bytes.
                    P_SW_OFSTS:Offset=$pipe+0x800,array(PIPES,PIPE_STRIDE),unordered;
                    /// Host publication doorbell.
                    P_EVNT_REG:Offset=$pipe+0x818,array(PIPES,PIPE_STRIDE);
                    /// Descriptor base.
                    P_DESC_FIFO_ADDR:u32=$pipe+0x81c,array(PIPES,PIPE_STRIDE),unordered;
                    /// Data and descriptor FIFO sizes.
                    P_FIFO_SIZES:u32=$pipe+0x820,array(PIPES,PIPE_STRIDE),unordered;
                    /// Pipe event threshold.
                    P_EVNT_GEN_TRSHLD:u32=$pipe+0x828,array(PIPES,PIPE_STRIDE),unordered;
                    /// High address nibble.
                    P_DESC_FIFO_ADDR_MSB:u32=$pipe+0x914,array(PIPES,PIPE_STRIDE),unordered;
                }
            }
            pub(super) const fn environment(ee: usize) -> Environment {
                Environment {
                    revision: REVISION,
                    count: NUM_PIPES,
                    sources: IRQ_SRCS_EE.at(ee, $stride),
                    mask: IRQ_SRCS_MSK_EE.at(ee, $stride),
                    attr: PIPE_ATTR_EE.at(ee, $stride),
                }
            }
            pub(super) const fn channel(index: usize) -> Channel {
                Channel {
                    ctrl: P_CTRL.at(index, PIPE_STRIDE),
                    rst: P_RST.at(index, PIPE_STRIDE),
                    halt: P_HALT.at(index, PIPE_STRIDE),
                    status: P_IRQ_STTS.at(index, PIPE_STRIDE),
                    clear: P_IRQ_CLR.at(index, PIPE_STRIDE),
                    enable: P_IRQ_EN.at(index, PIPE_STRIDE),
                    cursor: P_SW_OFSTS.at(index, PIPE_STRIDE),
                    event: P_EVNT_REG.at(index, PIPE_STRIDE),
                    base: P_DESC_FIFO_ADDR.at(index, PIPE_STRIDE),
                    sizes: P_FIFO_SIZES.at(index, PIPE_STRIDE),
                    threshold: P_EVNT_GEN_TRSHLD.at(index, PIPE_STRIDE),
                    high: P_DESC_FIFO_ADDR_MSB.at(index, PIPE_STRIDE),
                }
            }
        }
    };
}
layout!(
    v14,
    "BAM v1.4 register map.",
    4,
    0x3c,
    0x800,
    0x80,
    8,
    0x1000
);
layout!(
    v17,
    "BAM v1.7 register map.",
    0x1000,
    0x1008,
    0x3000,
    0x1000,
    16,
    0x13000
);
layout!(
    v20,
    "BAM v2.0 register map.",
    0x1000,
    0x1008,
    0x3000,
    0x1000,
    8,
    0xc000
);
impl Layout {
    /// Full map for tracing and DMA audits.
    #[must_use]
    pub const fn map(self) -> RegMap {
        match self {
            Self::V1_4 => v14::BAM,
            Self::V1_7 => v17::BAM,
            Self::V2_0 => v20::BAM,
        }
    }
    /// Execution-environment register offsets.
    #[must_use]
    pub const fn environment(self, ee: u8) -> Environment {
        match self {
            Self::V1_4 => v14::environment(ee as usize),
            Self::V1_7 => v17::environment(ee as usize),
            Self::V2_0 => v20::environment(ee as usize),
        }
    }
    /// Hardware pipe offsets.
    #[must_use]
    pub const fn channel(self, id: u8) -> Channel {
        match self {
            Self::V1_4 => v14::channel(id as usize),
            Self::V1_7 => v17::channel(id as usize),
            Self::V2_0 => v20::channel(id as usize),
        }
    }
    /// EE address slots. Actual hardware can expose fewer.
    #[must_use]
    pub const fn environments(self) -> u8 {
        match self {
            Self::V1_7 => 16,
            Self::V1_4 | Self::V2_0 => 8,
        }
    }
}

#[inline]
pub(crate) fn read<T: Register + Access>(m: &impl Mmio, r: Reg<T>) -> Result<T> {
    let value = m.read(r);
    if value.is_all_ones() {
        Err(Error::Gone)
    } else {
        Ok(value)
    }
}
impl Environment {
    /// A pipe bitmap can legitimately fill all 32 bits.
    pub(crate) fn bitmap(self, m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
        let value = m.read(r);
        if value == u32::MAX {
            read(m, self.revision)?;
        }
        Ok(value)
    }
}

//! The HD Audio controller registers both Intel HD Audio hosts program
//! (Intel HD Audio Specification 1.0a §3.3, Linux
//! `include/sound/hda_register.h`; the SOF copies in
//! `sound/soc/sof/intel/hda.h` carry the same layouts under `SOF_HDA_*`
//! names).
//!
//! Only layouts live here: the global capability, control and interrupt
//! words, the stream descriptor block ([`sd`], at [`sd_base`]), the
//! capability header and the registers of the Skylake+ capability
//! structures ([`caps`], [`pp`], [`spb`], [`drsm`], [`ml`]), and the Intel
//! vendor-specific registers ([`vs`]). Each driver keeps its own
//! `hw::regs!` map of BAR 0 under its own Linux names (`GCAP` in `halos-hda`,
//! `SOF_HDA_GCAP` in `halos-sof`), typed with these.

use hda_spec::StreamFormat;
use hw::bitfield;

// ---------------------------------------------------------------------------
// Global registers
// ---------------------------------------------------------------------------

bitfield! {
    /// Global Capabilities (`AZX_REG_GCAP`, `SOF_HDA_GCAP`, 16 bits).
    pub struct Gcap(u16) {
        /// 64-bit addressing supported (`AZX_GCAP_64OK`).
        OK64: [0],
        /// Number of serial data out signals, minus one (`AZX_GCAP_NSDO`).
        NSDO: [1..3],
        /// Number of bidirectional streams (`AZX_GCAP_BSS`).
        BSS: [3..8],
        /// Number of input streams (`AZX_GCAP_ISS`, `(gcap >> 8) & 0x0f`).
        ISS: [8..12],
        /// Number of output streams (`AZX_GCAP_OSS`, `(gcap >> 12) & 0x0f`).
        OSS: [12..16],
    }
}

bitfield! {
    /// Global Control (`AZX_REG_GCTL`, `SOF_HDA_GCTL`).
    pub struct Gctl(u32) {
        /// Controller reset, CRST: 0 holds the link in reset
        /// (`AZX_GCTL_RESET`, `SOF_HDA_GCTL_RESET`).
        RESET: [0],
        /// Flush control (`AZX_GCTL_FCNTRL`).
        FCNTRL: [1],
        /// Accept unsolicited responses (`AZX_GCTL_UNSOL`, `SOF_HDA_GCTL_UNSOL`).
        UNSOL: [8],
    }
}

bitfield! {
    /// Interrupt Control (`AZX_REG_INTCTL`, `SOF_HDA_INTCTL`); the same
    /// layout is Interrupt Status (`AZX_REG_INTSTS`, `SOF_HDA_INTSTS`).
    pub struct Intctl(u32) {
        /// Per-stream interrupt enables / status, bit `n` for stream `n`
        /// (`AZX_INT_ALL_STREAM`).
        STREAMS: [0..30],
        /// Controller interrupt enable / status: CORB memory error, RIRB
        /// response or overrun, STATESTS change (`AZX_INT_CTRL_EN`).
        CIE: [30],
        /// Global interrupt enable / status (`AZX_INT_GLOBAL_EN`,
        /// `SOF_HDA_INTSTS_GIS`).
        GIE: [31],
    }
}

/// Interrupt Status shares the Interrupt Control layout (SIS/CIS/GIS).
pub type Intsts = Intctl;

/// `INTCTL`/`INTSTS` controller bit (`AZX_INT_CTRL_EN`, `SOF_HDA_INT_CTRL_EN`).
pub const INT_CTRL_EN: u32 = 0x4000_0000;
/// `INTCTL`/`INTSTS` global bit (`AZX_INT_GLOBAL_EN`, `SOF_HDA_INT_GLOBAL_EN`).
pub const INT_GLOBAL_EN: u32 = 0x8000_0000;

// ---------------------------------------------------------------------------
// Stream descriptors
// ---------------------------------------------------------------------------

/// Offset of stream descriptor block 0 (`SDI0`; `SOF_HDA_ADSP_LOADER_BASE`).
pub const SD_BASE: usize = 0x80;
/// Distance between stream descriptor blocks (`SOF_HDA_ADSP_SD_ENTRY_SIZE`).
pub const SD_STRIDE: usize = 0x20;

/// Byte offset of stream `index`'s descriptor block
/// (`snd_hdac_stream_init`: `0x20 * idx + 0x80`; `SOF_STREAM_SD_OFFSET()`).
#[inline(always)]
#[must_use]
pub const fn sd_base(index: u8) -> usize {
    SD_BASE + SD_STRIDE * index as usize
}

bitfield! {
    /// Stream Descriptor Control, read as the dword Linux reads
    /// (`snd_hdac_stream_readl(.., SD_CTL)`, `SOF_HDA_ADSP_REG_SD_CTL`): the
    /// three control bytes plus the status byte at bits 24..32.
    pub struct SdCtl(u32) {
        /// Stream reset (`SD_CTL_STREAM_RESET`, SRST).
        SRST: [0],
        /// Stream run (`SD_CTL_DMA_START`, `SOF_HDA_SD_CTL_DMA_START`, RUN).
        RUN: [1],
        /// Interrupt on completion enable (`SD_INT_COMPLETE`, IOCE).
        IOCE: [2],
        /// FIFO error interrupt enable (`SD_INT_FIFO_ERR`, FEIE).
        FEIE: [3],
        /// Descriptor error interrupt enable (`SD_INT_DESC_ERR`, DEIE).
        DEIE: [4],
        /// Stripe control (`SD_CTL_STRIPE`).
        STRIPE: [16..18],
        /// Traffic priority (`SD_CTL_TRAFFIC_PRIO`); Linux sets it when not
        /// snooping.
        TP: [18],
        /// Bidirectional stream direction (`SD_CTL_DIR`): 1 = output.
        DIR: [19],
        /// Stream tag (`SD_CTL_STREAM_TAG_MASK`,
        /// `SOF_HDA_CL_SD_CTL_STREAM_TAG_MASK`), 1..=15; 0 is reserved.
        STRM: [20..24],
        /// Buffer completion interrupt status (status byte, RW1C).
        BCIS: [26],
        /// FIFO error (status byte, RW1C).
        FIFOE: [27],
        /// Descriptor error (status byte, RW1C).
        DESE: [28],
        /// FIFO ready (status byte).
        FIFORDY: [29],
    }
}

bitfield! {
    /// Stream Descriptor Status (`AZX_REG_SD_STS`), the byte at offset 3.
    pub struct SdSts(u8) {
        /// Buffer completion interrupt status (`SD_INT_COMPLETE`), RW1C.
        BCIS: [2],
        /// FIFO error (`SD_INT_FIFO_ERR`), RW1C.
        FIFOE: [3],
        /// Descriptor error (`SD_INT_DESC_ERR`), RW1C.
        DESE: [4],
        /// FIFO ready (`SD_STS_FIFO_READY`).
        FIFORDY: [5],
    }
}

/// The three interrupt bits of `SD_CTL`/`SD_STS`, enables in one and
/// write-one-to-clear status in the other (`SD_INT_MASK`,
/// `SOF_HDA_CL_DMA_SD_INT_MASK`).
pub const SD_INT_MASK: u8 = 0x1c;
/// Buffer completion (`SD_INT_COMPLETE`, `SOF_HDA_CL_DMA_SD_INT_COMPLETE`).
pub const SD_INT_COMPLETE: u8 = 0x04;
/// `SD_CTL` stripe field mask within the third byte (`SD_CTL_STRIPE_MASK`).
pub const SD_CTL_STRIPE_MASK: u8 = 0x3;
/// `SD_FIFOSIZE` value bits (`AZX_SD_FIFOSIZE_MASK`,
/// `SOF_HDA_SD_FIFOSIZE_FIFOS_MASK`).
pub const SD_FIFOSIZE_MASK: u16 = 0xffff;

/// Registers within a stream descriptor block (offsets from [`sd_base`]).
pub mod sd {
    use super::{SdCtl, SdSts, StreamFormat};

    hw::regs! {
        /// One stream descriptor block (`AZX_REG_SD_*`,
        /// `SOF_HDA_ADSP_REG_SD_*`), offsets within it.
        pub map SD {
            // The status and third control bytes first: lookups take the
            // first row covering an offset, and both sit inside `CTL`.
            /// Third byte of control: stripe, TP, DIR, STRM (`AZX_REG_SD_CTL_3B`).
            CTL_3B: u8 = 0x02;
            /// Status (`AZX_REG_SD_STS`).
            STS: SdSts = 0x03, unordered;
            /// Control (3 bytes) plus status, as one dword (`AZX_REG_SD_CTL`).
            CTL: SdCtl = 0x00;
            /// First byte of control: SRST, RUN, IOCE, FEIE, DEIE (Linux
            /// `snd_hdac_stream_updateb(.., SD_CTL, ..)`).
            CTL_B: u8 = 0x00;
            /// Link Position in Buffer (`AZX_REG_SD_LPIB`).
            LPIB: u32 = 0x04;
            /// Cyclic Buffer Length (`AZX_REG_SD_CBL`).
            CBL: u32 = 0x08;
            /// Last Valid Index (`AZX_REG_SD_LVI`): BDL entries minus one.
            LVI: u16 = 0x0c;
            /// FIFO Watermark (`AZX_REG_SD_FIFOW`).
            FIFOW: u16 = 0x0e;
            /// FIFO Size (`AZX_REG_SD_FIFOSIZE`): set by the controller once
            /// `FMT` is programmed.
            FIFOSIZE: u16 = 0x10;
            /// Stream Format (`AZX_REG_SD_FORMAT`).
            FORMAT: StreamFormat = 0x12;
            /// `AZX_REG_SD_FIFOL`.
            FIFOL: u16 = 0x14;
            /// BDL Pointer Lower (`AZX_REG_SD_BDLPL`, 128-byte aligned).
            BDLPL: u32 = 0x18;
            /// BDL Pointer Upper (`AZX_REG_SD_BDLPU`).
            BDLPU: u32 = 0x1c;
        }
    }
}

// ---------------------------------------------------------------------------
// Capability structures (Skylake and later; `snd_hdac_bus_parse_capabilities`,
// `hda_dsp_ctrl_get_caps`)
// ---------------------------------------------------------------------------

bitfield! {
    /// Capability header every linked-list entry starts with
    /// (`AZX_REG_CAP_HDR`; `SOF_HDA_CAP_ID_MASK`, `SOF_HDA_CAP_NEXT_MASK`).
    pub struct CapHdr(u32) {
        /// Offset of the next capability, 0 for the last (`AZX_CAP_HDR_NXT_PTR_MASK`).
        NXT_PTR: [0..16],
        /// Capability id (`AZX_CAP_HDR_ID_MASK`).
        ID: [16..28],
        /// Capability version (`AZX_CAP_HDR_VER_MASK`).
        VER: [28..32],
    }
}

/// Capability ids (`AZX_*_CAP_ID`, `SOF_HDA_*_CAP_ID`).
pub mod caps {
    /// Global Time Synchronization (`AZX_GTS_CAP_ID`).
    pub const GTS: u32 = 0x1;
    /// Multiple Links (`AZX_ML_CAP_ID`).
    pub const ML: u32 = 0x2;
    /// Processing Pipe, present when an audio DSP is (`AZX_PP_CAP_ID`).
    pub const PP: u32 = 0x3;
    /// Software Position Based FIFO (`AZX_SPB_CAP_ID`, `SOF_HDA_SPIB_CAP_ID`).
    pub const SPB: u32 = 0x4;
    /// DMA Resume (`AZX_DRSM_CAP_ID`).
    pub const DRSM: u32 = 0x5;
    /// Capabilities Linux walks at most (`HDAC_MAX_CAPS`, `SOF_HDA_MAX_CAPS`).
    pub const MAX_CAPS: usize = 10;
    /// Where the Global Time Synchronization registers sit on Skylake
    /// (`AZX_REG_GTS_BASE`).
    pub const GTS_BASE: usize = 0x520;
}

bitfield! {
    /// Processing Pipe Control (`AZX_REG_PP_PPCTL`, `SOF_HDA_REG_PP_PPCTL`).
    pub struct Ppctl(u32) {
        /// Per-stream DMA decoupling (`PROCEN`), bit `n` for stream `n`.
        PROCEN: [0..30],
        /// Global processing enable, the DSP (`AZX_PPCTL_GPROCEN`).
        GPROCEN: [30],
        /// Processing pipe interrupt enable (`AZX_PPCTL_PIE`).
        PIE: [31],
    }
}

/// The processing pipe capability's registers, relative to it.
pub mod pp {
    use hw::Reg;

    use super::Ppctl;

    /// `AZX_REG_PP_PPCH`: the capability header.
    pub const PPCH: Reg<u32> = Reg::new(0x00);
    /// `AZX_REG_PP_PPCTL`.
    pub const PPCTL: Reg<Ppctl> = Reg::new(0x04);
    /// `AZX_REG_PP_PPSTS`.
    pub const PPSTS: Reg<u32> = Reg::new(0x08);
}

/// The software position in buffer capability's registers, relative to it
/// (`AZX_REG_SPB_*`, `SOF_HDA_SPIB_*`).
pub mod spb {
    use hw::Reg;

    /// `AZX_REG_SPB_SPBFCH`: the capability header.
    pub const SPBFCH: Reg<u32> = Reg::new(0x00);
    /// `AZX_REG_SPB_SPBFCCTL`: one enable bit per stream.
    pub const SPBFCCTL: Reg<u32> = Reg::new(0x04);
    /// `AZX_SPB_BASE + AZX_SPB_SPIB`: stream 0's software position in buffer.
    pub const SPIB: Reg<u32> = Reg::new(0x08);
    /// `AZX_SPB_BASE + AZX_SPB_MAXFIFO`: stream 0's max FIFO.
    pub const MAXFIFO: Reg<u32> = Reg::new(0x0c);
    /// Distance between per-stream register pairs (`AZX_SPB_INTERVAL`,
    /// `SOF_HDA_SPIB_INTERVAL`).
    pub const INTERVAL: usize = 0x08;
    /// Where the structure sits on Skylake (`AZX_REG_SPB_BASE_ADDR`).
    pub const BASE_ADDR: usize = 0x700;

    /// Stream `index`'s `SPIB` (`snd_hdac_ext_stream_set_spib()`,
    /// `hda_dsp_stream_spib_config()`).
    #[inline]
    #[must_use]
    pub const fn spib(index: u8) -> Reg<u32> {
        Reg::new(SPIB.offset + INTERVAL * index as usize)
    }
}

/// The DMA resume capability's registers, relative to it (`AZX_REG_DRSM_*`).
pub mod drsm {
    /// `AZX_REG_DRSM_CTL`.
    pub const CTL: usize = 0x4;
    /// First per-stream DPIB resume register (`AZX_DRSM_BASE`).
    pub const BASE: usize = 0x08;
    /// Distance between them (`AZX_DRSM_INTERVAL`).
    pub const INTERVAL: usize = 0x08;
}

/// The multi-link capability's registers, relative to it (`AZX_REG_ML_*`).
pub mod ml {
    /// Multi-link capability header (`AZX_REG_ML_MLCH`).
    pub const MLCH: usize = 0x00;
    /// Multi-link capability declaration (`AZX_REG_ML_MLCD`).
    pub const MLCD: usize = 0x04;
    /// First link's registers (`AZX_ML_BASE`).
    pub const BASE: usize = 0x40;
    /// Distance between links (`AZX_ML_INTERVAL`).
    pub const INTERVAL: usize = 0x40;
    /// Link capabilities (`AZX_REG_ML_LCAP`).
    pub const LCAP: usize = 0x00;
    /// Link control (`AZX_REG_ML_LCTL`).
    pub const LCTL: usize = 0x04;
    /// Link output stream id valid (`AZX_REG_ML_LOSIDV`).
    pub const LOSIDV: usize = 0x08;
    /// Link SDI identifier (`AZX_REG_ML_LSDIID`).
    pub const LSDIID: usize = 0x0c;
}

bitfield! {
    /// Multi-link Link Control (`AZX_REG_ML_LCTL`), as `intel_init_lctl` uses it.
    pub struct MlLctl(u32) {
        /// Stream clock frequency select (`AZX_ML_LCTL_SCF`, ALT == 0).
        SCF: [0..4],
        /// Set power active (`AZX_ML_LCTL_SPA`).
        SPA: [16],
        /// Current power active (`AZX_ML_LCTL_CPA`).
        CPA: [23],
    }
}

// ---------------------------------------------------------------------------
// Intel vendor-specific registers
// ---------------------------------------------------------------------------

/// Skylake+ vendor-specific registers (`AZX_REG_VS_*`; SOF's `HDA_VS_INTEL_*`
/// and `SOF_HDA_VS_*`).
pub mod vs {
    /// `AZX_REG_VS_EM1`.
    pub const EM1: usize = 0x1000;
    /// `AZX_REG_VS_EM2` (`HDA_VS_INTEL_EM2`).
    pub const EM2: usize = 0x1030;
    /// `AZX_REG_VS_EM4L`: `bxt_reduce_dma_latency` keeps bits 20..22 only.
    pub const EM4L: usize = 0x1040;
    /// `AZX_REG_VS_LTRP` (`HDA_VS_INTEL_LTRP`).
    pub const LTRP: usize = 0x1048;
    /// `AZX_REG_VS_D0I3C` (`SOF_HDA_VS_D0I3C`).
    pub const D0I3C: usize = 0x104a;
    /// `AZX_REG_VS_PCE`.
    pub const PCE: usize = 0x104b;
    /// Per-stream DMA position in buffer base (`AZX_REG_VS_SDXDPIB_XBASE`).
    pub const SDXDPIB_XBASE: usize = 0x1084;
    /// Per-stream DMA position stride (`AZX_REG_VS_SDXDPIB_XINTERVAL`).
    pub const SDXDPIB_XINTERVAL: usize = 0x20;
}

bitfield! {
    /// `AZX_REG_VS_D0I3C` / `MTL_HDA_VS_D0I3C` (a byte).
    pub struct D0i3c(u8) {
        /// Command in progress (`AZX_REG_VS_D0I3C_CIP`).
        CIP: [0],
        /// D0i3 requested (`AZX_REG_VS_D0I3C_I3`).
        I3: [2],
    }
}

bitfield! {
    /// `AZX_REG_VS_EM2` (`HDA_VS_INTEL_EM2`).
    pub struct Em2(u32) {
        /// DMI link L1 entry allowed (`HDA_VS_INTEL_EM2_L1SEN`).
        L1SEN: [13],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_match_linux() {
        assert_eq!(sd_base(0), 0x80);
        assert_eq!(sd_base(4), 0x100);
        assert_eq!(sd_base(7), 0x160);
        assert_eq!(sd::STS.offset, 0x03);
        assert_eq!(sd::LPIB.offset, 0x04);
        assert_eq!(sd::CBL.offset, 0x08);
        assert_eq!(sd::LVI.offset, 0x0c);
        assert_eq!(sd::FORMAT.offset, 0x12);
        assert_eq!(sd::BDLPL.offset, 0x18);
        assert_eq!(sd::BDLPU.offset, 0x1c);
        // SOF_HDA_SPIB_BASE + SOF_HDA_SPIB_SPIB / _MAXFIFO.
        assert_eq!(spb::spib(0).offset, 0x08);
        assert_eq!(spb::spib(3).offset, 0x20);
        assert_eq!(spb::MAXFIFO.offset, 0x0c);
        assert_eq!(pp::PPCTL.offset, 0x04);
        assert_eq!(vs::D0I3C, 0x104a);
    }

    #[test]
    fn maps_name_every_access() {
        use hw::regmap::lookup;
        assert_eq!(lookup(sd::SD, 0x12).unwrap().reg.name, "FORMAT");
        assert_eq!(lookup(sd::SD, 0x03).unwrap().reg.name, "STS");
        assert_eq!(lookup(sd::SD, 0x00).unwrap().reg.name, "CTL");
        assert!(!lookup(sd::SD, 0x03).unwrap().reg.ordered);
    }

    #[test]
    fn bits_match_linux() {
        assert_eq!(Gcap::OK64.mask(), 1);
        assert_eq!(Gcap::NSDO.mask(), 3 << 1);
        assert_eq!(Gcap::BSS.mask(), 31 << 3);
        assert_eq!(Gcap::ISS.mask(), 15 << 8);
        assert_eq!(Gcap::OSS.mask(), 15 << 12);
        assert_eq!(Gctl::RESET.mask(), 1);
        assert_eq!(Gctl::UNSOL.mask(), 1 << 8);
        assert_eq!(Intctl::CIE.mask(), INT_CTRL_EN);
        assert_eq!(Intctl::GIE.mask(), INT_GLOBAL_EN);
        assert_eq!(SdCtl::STRM.mask(), 0xf << 20);
        assert_eq!(SdCtl::STRIPE.mask(), 3 << 16);
        assert_eq!(SdCtl::TP.mask(), 1 << 18);
        assert_eq!(SdCtl::DIR.mask(), 1 << 19);
        assert_eq!(
            SdSts::BCIS.mask() | SdSts::FIFOE.mask() | SdSts::DESE.mask(),
            SD_INT_MASK
        );
        assert_eq!(SdSts::BCIS.mask(), SD_INT_COMPLETE);
        assert_eq!(SdSts::FIFORDY.mask(), 0x20);
        assert_eq!(CapHdr::NXT_PTR.mask(), 0xffff);
        assert_eq!(CapHdr::ID.mask(), 0x0fff_0000);
        assert_eq!(Ppctl::GPROCEN.mask(), 1 << 30);
        assert_eq!(Ppctl::PIE.mask(), 1 << 31);
        assert_eq!(Em2::L1SEN.mask(), 1 << 13);
        assert_eq!(D0i3c::I3.mask(), 1 << 2);
    }
}

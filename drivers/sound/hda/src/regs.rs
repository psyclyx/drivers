//! The controller register map (Intel HD Audio Specification 1.0a §3.3,
//! Linux `include/sound/hda_register.h`).
//!
//! Every offset and bit position carries the name Linux gives it
//! (`AZX_REG_*`, `AZX_GCTL_*`, `SD_CTL_*`...) so a reader can cross-reference
//! the two trees. The controller registers are a mix of widths (byte, word,
//! dword); each [`Reg`](hw::Reg) is typed with the width Linux accesses it at, so a
//! `CORBWP` write is the 16-bit store `snd_hdac_chip_writew` makes and never
//! clobbers `CORBRP` next to it.
//!
//! The eight-plus stream descriptor blocks start at 0x80 and are 0x20 bytes
//! apart (`SDI0=0x80, SDI1=0xa0, ... SDO3=0x160`); [`sd`] holds the offsets
//! within a block and [`sd_base`] the block's base, so a stream owner works
//! through a [`Window`](hw::Window) over its own block.

use hw::bitfield;

use crate::wire::StreamFormat;

// ---------------------------------------------------------------------------
// Global registers
// ---------------------------------------------------------------------------

bitfield! {
    /// Global Capabilities (`AZX_REG_GCAP`, 16 bits).
    pub struct Gcap(u16) {
        /// 64-bit addressing supported (`AZX_GCAP_64OK`).
        OK64: [0],
        /// Number of serial data out signals, minus one (`AZX_GCAP_NSDO`).
        NSDO: [1..3],
        /// Number of bidirectional streams (`AZX_GCAP_BSS`).
        BSS: [3..8],
        /// Number of input streams (`AZX_GCAP_ISS`).
        ISS: [8..12],
        /// Number of output streams (`AZX_GCAP_OSS`).
        OSS: [12..16],
    }
}

bitfield! {
    /// Global Control (`AZX_REG_GCTL`).
    pub struct Gctl(u32) {
        /// Controller reset: 0 puts the link in reset (`AZX_GCTL_RESET`, CRST).
        RESET: [0],
        /// Flush control (`AZX_GCTL_FCNTRL`).
        FCNTRL: [1],
        /// Accept unsolicited responses (`AZX_GCTL_UNSOL`).
        UNSOL: [8],
    }
}

bitfield! {
    /// Global Status (`AZX_REG_GSTS`).
    pub struct Gsts(u16) {
        /// Flush status (`AZX_GSTS_FSTS`).
        FSTS: [1],
    }
}

bitfield! {
    /// Interrupt Control (`AZX_REG_INTCTL`); the same layout is Interrupt
    /// Status (`AZX_REG_INTSTS`).
    pub struct Intctl(u32) {
        /// Per-stream interrupt enables / status, bit `n` for stream `n`
        /// (`AZX_INT_ALL_STREAM`).
        STREAMS: [0..30],
        /// Controller interrupt enable / status: CORB memory error, RIRB
        /// response or overrun, STATESTS change (`AZX_INT_CTRL_EN`).
        CIE: [30],
        /// Global interrupt enable / status (`AZX_INT_GLOBAL_EN`).
        GIE: [31],
    }
}

/// Interrupt Status shares the Interrupt Control layout (SIS/CIS/GIS).
pub type Intsts = Intctl;

bitfield! {
    /// CORB Write Pointer (`AZX_REG_CORBWP`): index of the last valid entry.
    pub struct Corbwp(u16) {
        /// Write pointer.
        WP: [0..8],
    }
}

bitfield! {
    /// CORB Read Pointer (`AZX_REG_CORBRP`).
    pub struct Corbrp(u16) {
        /// Read pointer: last entry the DMA engine fetched.
        RP: [0..8],
        /// Read pointer reset (`AZX_CORBRP_RST`): write 1, wait for it to
        /// read 1, write 0, wait for 0.
        RST: [15],
    }
}

bitfield! {
    /// CORB Control (`AZX_REG_CORBCTL`).
    pub struct Corbctl(u8) {
        /// CORB memory error interrupt enable (`AZX_CORBCTL_CMEIE`).
        CMEIE: [0],
        /// Enable the CORB DMA engine (`AZX_CORBCTL_RUN`).
        RUN: [1],
    }
}

bitfield! {
    /// CORB Status (`AZX_REG_CORBSTS`).
    pub struct Corbsts(u8) {
        /// CORB memory error indication (`AZX_CORBSTS_CMEI`), RW1C.
        CMEI: [0],
    }
}

bitfield! {
    /// CORB / RIRB Size (`AZX_REG_CORBSIZE`, `AZX_REG_RIRBSIZE`).
    pub struct RingSize(u8) {
        /// Selected size: 0 = 2 entries, 1 = 16, 2 = 256.
        SIZE: [0..2],
        /// Size capability bits: bit 4 = 2 entries, bit 5 = 16, bit 6 = 256.
        SZCAP: [4..8],
    }
}

/// `CORBSIZE`/`RIRBSIZE` encoding of 256 entries, the only size Linux programs
/// (`snd_hdac_bus_init_cmd_io`: "set the corb size to 256 entries (ULI
/// requires explicitly)").
pub const RING_SIZE_256: u8 = 0x02;

bitfield! {
    /// RIRB Write Pointer (`AZX_REG_RIRBWP`).
    pub struct Rirbwp(u16) {
        /// Write pointer: last entry the controller wrote.
        WP: [0..8],
        /// Write pointer reset (`AZX_RIRBWP_RST`), write-only.
        RST: [15],
    }
}

bitfield! {
    /// RIRB Control (`AZX_REG_RIRBCTL`).
    pub struct Rirbctl(u8) {
        /// Response interrupt enable (`AZX_RBCTL_IRQ_EN`, RINTCTL).
        IRQ_EN: [0],
        /// Enable the RIRB DMA engine (`AZX_RBCTL_DMA_EN`).
        DMA_EN: [1],
        /// Response overrun interrupt enable (`AZX_RBCTL_OVERRUN_EN`).
        OVERRUN_EN: [2],
    }
}

bitfield! {
    /// RIRB Status (`AZX_REG_RIRBSTS`), RW1C.
    pub struct Rirbsts(u8) {
        /// Response interrupt (`AZX_RBSTS_IRQ`, RINTFL): `RINTCNT` responses
        /// arrived, or the CORB drained with responses pending.
        IRQ: [0],
        /// Response overrun (`AZX_RBSTS_OVERRUN`, RIRBOIS).
        OVERRUN: [2],
    }
}

bitfield! {
    /// Immediate Command Status (`AZX_REG_IRS`, ICIS).
    pub struct Irs(u16) {
        /// Immediate command busy (`AZX_IRS_BUSY`, ICB): set by the driver
        /// to send `IC`; clear when the codec answered.
        BUSY: [0],
        /// Immediate result valid (`AZX_IRS_VALID`, IRV), RW1C.
        VALID: [1],
        /// Immediate command version (ICVER).
        VER: [2],
        /// Immediate response is unsolicited (IRRUNSOL).
        UNSOL: [3],
        /// Codec address of the response (IRRADD).
        ADDR: [4..8],
    }
}

bitfield! {
    /// DMA Position Lower Base Address (`AZX_REG_DPLBASE`).
    pub struct Dplbase(u32) {
        /// Enable the position buffer (`AZX_DPLBASE_ENABLE`).
        ENABLE: [0],
        /// Bits 31:7 of the position buffer address (128-byte aligned).
        BASE: [7..32],
    }
}

impl Dplbase {
    /// The register value for the low half of `addr` with `enable`.
    #[inline]
    #[must_use]
    pub const fn for_addr(addr_lo: u32, enable: bool) -> Self {
        Self((addr_lo & !0x7f) | (enable as u32))
    }
}

hw::regs! {
    /// The controller's global registers (`AZX_REG_*`), with the stream
    /// descriptor blocks as arrays so a trace of BAR0 names every access
    /// (the `SD_*` rows name stream 0's block; stream `n` is
    /// `.at(n, SD_STRIDE)`, and a [`Stream`](crate::stream::Stream) reaches
    /// its own block through [`sd`]).
    pub map HDA {
        /// Global Capabilities.
        GCAP: Gcap = 0x00;
        /// Minor Version.
        VMIN: u8 = 0x02;
        /// Major Version.
        VMAJ: u8 = 0x03;
        /// Output Payload Capability (words).
        OUTPAY: u16 = 0x04;
        /// Input Payload Capability (words).
        INPAY: u16 = 0x06;
        /// Global Control.
        GCTL: Gctl = 0x08;
        /// `GCTL` as the byte Linux polls CRST through (`snd_hdac_chip_readb(bus, GCTL)`).
        GCTL_B: u8 = 0x08;
        /// Wake Enable: one bit per codec address.
        WAKEEN: u16 = 0x0c, unordered;
        /// State Change Status: one bit per codec that asserted its
        /// presence after a link reset, RW1C.
        STATESTS: u16 = 0x0e, unordered;
        /// Global Status.
        GSTS: Gsts = 0x10;
        /// Global Capabilities 2 (`AZX_REG_GCAP2`).
        GCAP2: u16 = 0x12;
        /// Linked List Capabilities Header: offset of the first capability
        /// structure (`AZX_REG_LLCH`, Skylake+).
        LLCH: u16 = 0x14;
        /// Output Stream Payload Capability.
        OUTSTRMPAY: u16 = 0x18;
        /// Input Stream Payload Capability.
        INSTRMPAY: u16 = 0x1a;
        /// Interrupt Control.
        INTCTL: Intctl = 0x20, unordered;
        /// Interrupt Status.
        INTSTS: Intsts = 0x24, unordered;
        /// Wall Clock Counter: 24 MHz, free running (`AZX_REG_WALLCLK`).
        WALLCLK: u32 = 0x30;
        /// Stream Synchronization on old ICH controllers (`AZX_REG_OLD_SSYNC`).
        OLD_SSYNC: u32 = 0x34;
        /// Stream Synchronization (`AZX_REG_SSYNC`): one bit per stream.
        SSYNC: u32 = 0x38;
        /// CORB Lower Base Address (128-byte aligned).
        CORBLBASE: u32 = 0x40;
        /// CORB Upper Base Address.
        CORBUBASE: u32 = 0x44;
        /// CORB Write Pointer: the doorbell that publishes verbs.
        CORBWP: Corbwp = 0x48;
        /// CORB Read Pointer.
        CORBRP: Corbrp = 0x4a;
        /// CORB Control.
        CORBCTL: Corbctl = 0x4c;
        /// CORB Status.
        CORBSTS: Corbsts = 0x4d, unordered;
        /// CORB Size.
        CORBSIZE: RingSize = 0x4e;
        /// RIRB Lower Base Address (128-byte aligned).
        RIRBLBASE: u32 = 0x50;
        /// RIRB Upper Base Address.
        RIRBUBASE: u32 = 0x54;
        /// RIRB Write Pointer.
        RIRBWP: Rirbwp = 0x58;
        /// Response Interrupt Count (`AZX_REG_RINTCNT`): raise
        /// `RIRBSTS.IRQ` after this many responses (0 means 256).
        RINTCNT: u16 = 0x5a;
        /// RIRB Control.
        RIRBCTL: Rirbctl = 0x5c;
        /// RIRB Status.
        RIRBSTS: Rirbsts = 0x5d, unordered;
        /// RIRB Size.
        RIRBSIZE: RingSize = 0x5e;
        /// Immediate Command Output Interface (`AZX_REG_IC`, ICOI): the verb.
        IC: u32 = 0x60;
        /// Immediate Response Input Interface (`AZX_REG_IR`, ICII): the response.
        IR: u32 = 0x64;
        /// Immediate Command Status (`AZX_REG_IRS`, ICIS).
        IRS: Irs = 0x68;
        /// DMA Position Lower Base Address.
        DPLBASE: Dplbase = 0x70;
        /// DMA Position Upper Base Address.
        DPUBASE: u32 = 0x74;
        // SD_STS before SD_CTL: lookups take the first row that covers an
        // offset, and the status byte sits inside the control dword.
        /// Stream descriptor status (`SD_STS`), stream 0's.
        SD_STS: SdSts = SD_BASE + 0x03, array(MAX_STREAMS, SD_STRIDE), unordered;
        /// Stream descriptor control (`SD_CTL`), stream 0's.
        SD_CTL: SdCtl = SD_BASE, array(MAX_STREAMS, SD_STRIDE);
        /// Link Position in Buffer (`SD_LPIB`), stream 0's.
        SD_LPIB: u32 = SD_BASE + 0x04, array(MAX_STREAMS, SD_STRIDE);
        /// Cyclic Buffer Length (`SD_CBL`), stream 0's.
        SD_CBL: u32 = SD_BASE + 0x08, array(MAX_STREAMS, SD_STRIDE);
        /// Last Valid Index (`SD_LVI`), stream 0's.
        SD_LVI: u16 = SD_BASE + 0x0c, array(MAX_STREAMS, SD_STRIDE);
        /// FIFO Size (`SD_FIFOSIZE`), stream 0's.
        SD_FIFOSIZE: u16 = SD_BASE + 0x10, array(MAX_STREAMS, SD_STRIDE);
        /// Stream Format (`SD_FORMAT`), stream 0's.
        SD_FORMAT: StreamFormat = SD_BASE + 0x12, array(MAX_STREAMS, SD_STRIDE);
        /// BDL Pointer Lower (`SD_BDLPL`), stream 0's.
        SD_BDLPL: u32 = SD_BASE + 0x18, array(MAX_STREAMS, SD_STRIDE);
        /// BDL Pointer Upper (`SD_BDLPU`), stream 0's.
        SD_BDLPU: u32 = SD_BASE + 0x1c, array(MAX_STREAMS, SD_STRIDE);
    }
}

/// Stream descriptor blocks `INTCTL`'s stream bits can address
/// (`AZX_INT_ALL_STREAM` is 30 bits).
pub const MAX_STREAMS: usize = 30;

/// `INTCTL`/`INTSTS` stream bits (`AZX_INT_ALL_STREAM`).
pub const INT_ALL_STREAM: u32 = 0x3fff_ffff;
/// `INTCTL`/`INTSTS` controller bit (`AZX_INT_CTRL_EN`).
pub const INT_CTRL_EN: u32 = 0x4000_0000;
/// `INTCTL`/`INTSTS` global bit (`AZX_INT_GLOBAL_EN`).
pub const INT_GLOBAL_EN: u32 = 0x8000_0000;
/// Codec slots the controller side supports (`HDA_MAX_CODECS`).
pub const MAX_CODECS: usize = 8;
/// `STATESTS` bits Linux clears and detects codecs with
/// (`STATESTS_INT_MASK`: `(1 << HDA_MAX_CODECS) - 1`).
pub const STATESTS_INT_MASK: u16 = (1 << MAX_CODECS) - 1;
/// Highest codec address a verb can carry (`HDA_MAX_CODEC_ADDRESS`).
pub const MAX_CODEC_ADDRESS: u8 = 0x0f;
/// `RIRBSTS` response bit (`RIRB_INT_RESPONSE`).
pub const RIRB_INT_RESPONSE: u8 = 0x01;
/// `RIRBSTS` overrun bit (`RIRB_INT_OVERRUN`).
pub const RIRB_INT_OVERRUN: u8 = 0x04;
/// Both `RIRBSTS` bits (`RIRB_INT_MASK`).
pub const RIRB_INT_MASK: u8 = 0x05;
/// CORB entries ("so far hardcoded", `AZX_MAX_CORB_ENTRIES`).
pub const MAX_CORB_ENTRIES: u32 = 256;
/// RIRB entries (`AZX_MAX_RIRB_ENTRIES`).
pub const MAX_RIRB_ENTRIES: u32 = 256;
/// Bytes Linux allocates for one stream's BDL (`BDL_SIZE`).
pub const BDL_SIZE: usize = 4096;
/// BDL entries that fit (`AZX_MAX_BDL_ENTRIES`).
pub const MAX_BDL_ENTRIES: usize = BDL_SIZE / 16;
/// Periods per buffer Linux allows (`AZX_MAX_FRAG`).
pub const MAX_FRAG: u32 = 32;
/// Linux's artificial per-stream buffer limit (`AZX_MAX_BUF_SIZE`, 4 MiB).
pub const MAX_BUF_SIZE: u32 = 4 * 1024 * 1024;
// ---------------------------------------------------------------------------
// PCI configuration space (`azx_init_pci`; `sound/hda/controllers/intel.c`)
// ---------------------------------------------------------------------------

/// `AZX_PCIREG_TCSEL`: the Traffic Class Select byte; `azx_init_pci` clears
/// bits 0-2 unless `NO_TCSEL` ("clears playback static on some HD Audio
/// codecs").
pub const PCIREG_TCSEL: u16 = 0x44;
/// The `TCSEL` bits `azx_init_pci` clears.
pub const PCIREG_TCSEL_MASK: u8 = 0x07;
/// `ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR`: the ATI SB450..SB900 / AMD Hudson
/// miscellaneous control byte holding the snoop enable.
pub const ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR: u16 = 0x42;
/// `ATI_SB450_HDAUDIO_ENABLE_SNOOP`.
pub const ATI_SB450_HDAUDIO_ENABLE_SNOOP: u8 = 0x02;
/// The bits of `ATI_SB450_HDAUDIO_MISC_CNTR2_ADDR` `azx_init_pci` rewrites.
pub const ATI_SB450_HDAUDIO_SNOOP_MASK: u8 = 0x07;
/// `NVIDIA_HDA_TRANSREG_ADDR`.
pub const NVIDIA_HDA_TRANSREG_ADDR: u16 = 0x4e;
/// `NVIDIA_HDA_ENABLE_COHBITS`: written under a `0x0f` mask.
pub const NVIDIA_HDA_ENABLE_COHBITS: u8 = 0x0f;
/// `NVIDIA_HDA_ISTRM_COH`: input stream coherence byte.
pub const NVIDIA_HDA_ISTRM_COH: u16 = 0x4d;
/// `NVIDIA_HDA_OSTRM_COH`: output stream coherence byte.
pub const NVIDIA_HDA_OSTRM_COH: u16 = 0x4c;
/// `NVIDIA_HDA_ENABLE_COHBIT`: written under a `0x01` mask.
pub const NVIDIA_HDA_ENABLE_COHBIT: u8 = 0x01;
/// `INTEL_SCH_HDA_DEVC`: the SCH/PCH device-control word.
pub const INTEL_SCH_HDA_DEVC: u16 = 0x78;
/// `INTEL_SCH_HDA_DEVC_NOSNOOP`: set when snooping is off.
pub const INTEL_SCH_HDA_DEVC_NOSNOOP: u16 = 1 << 11;
/// Wall clock frequency in Hz (`WALLCLK` "24Mhz source").
pub const WALLCLK_HZ: u32 = 24_000_000;

// ---------------------------------------------------------------------------
// Stream descriptors
// ---------------------------------------------------------------------------

/// Offset of stream descriptor block 0 (`SDI0`).
pub const SD_BASE: usize = 0x80;
/// Distance between stream descriptor blocks.
pub const SD_STRIDE: usize = 0x20;

/// Byte offset of stream `index`'s descriptor block
/// (`snd_hdac_stream_init`: `0x20 * idx + 0x80`).
#[inline(always)]
#[must_use]
pub const fn sd_base(index: u8) -> usize {
    SD_BASE + SD_STRIDE * index as usize
}

bitfield! {
    /// Stream Descriptor Control, read as the dword Linux reads
    /// (`snd_hdac_stream_readl(.., SD_CTL)`): the three control bytes plus
    /// the status byte at bits 24..32.
    pub struct SdCtl(u32) {
        /// Stream reset (`SD_CTL_STREAM_RESET`, SRST).
        SRST: [0],
        /// Stream run (`SD_CTL_DMA_START`, RUN).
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
        /// Stream tag (`SD_CTL_STREAM_TAG_MASK`), 1..=15; 0 is reserved.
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

/// The three interrupt bits of `SD_CTL`/`SD_STS` (`SD_INT_MASK`).
pub const SD_INT_MASK: u8 = 0x1c;
/// `SD_CTL` stripe field mask within the third byte (`SD_CTL_STRIPE_MASK`).
pub const SD_CTL_STRIPE_MASK: u8 = 0x3;
/// `SD_FIFOSIZE` value bits (`AZX_SD_FIFOSIZE_MASK`).
pub const SD_FIFOSIZE_MASK: u16 = 0xffff;

/// Registers within a stream descriptor block (offsets from [`sd_base`]).
pub mod sd {
    use super::{SdCtl, SdSts, StreamFormat};

    hw::regs! {
        /// One stream descriptor block (`AZX_REG_SD_*`), offsets within it.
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
// Capability structures (Skylake and later; `snd_hdac_bus_parse_capabilities`)
// ---------------------------------------------------------------------------

bitfield! {
    /// Capability header (`AZX_REG_CAP_HDR`).
    pub struct CapHdr(u32) {
        /// Offset of the next capability, 0 for the last (`AZX_CAP_HDR_NXT_PTR_MASK`).
        NXT_PTR: [0..16],
        /// Capability id (`AZX_CAP_HDR_ID_MASK`).
        ID: [16..28],
        /// Capability version (`AZX_CAP_HDR_VER_MASK`).
        VER: [28..32],
    }
}

/// Capability ids and the per-capability register offsets Linux knows.
pub mod caps {
    /// Global Time Synchronization (`AZX_GTS_CAP_ID`).
    pub const GTS: u32 = 0x1;
    /// Multiple Links (`AZX_ML_CAP_ID`).
    pub const ML: u32 = 0x2;
    /// Processing Pipe, present when an audio DSP is (`AZX_PP_CAP_ID`).
    pub const PP: u32 = 0x3;
    /// Software Position Based FIFO (`AZX_SPB_CAP_ID`).
    pub const SPB: u32 = 0x4;
    /// DMA Resume (`AZX_DRSM_CAP_ID`).
    pub const DRSM: u32 = 0x5;
    /// Capabilities Linux walks at most (`HDAC_MAX_CAPS`).
    pub const MAX_CAPS: usize = 10;

    /// SPB capability header (`AZX_REG_SPB_SPBFCH`).
    pub const SPB_SPBFCH: usize = 0x00;
    /// SPB control: one enable bit per stream (`AZX_REG_SPB_SPBFCCTL`).
    pub const SPB_SPBFCCTL: usize = 0x04;
    /// First per-stream SPB register pair (`AZX_SPB_BASE`).
    pub const SPB_BASE: usize = 0x08;
    /// Distance between per-stream SPB pairs (`AZX_SPB_INTERVAL`).
    pub const SPB_INTERVAL: usize = 0x08;
    /// Software Position In Buffer within a pair (`AZX_SPB_SPIB`).
    pub const SPB_SPIB: usize = 0x00;
    /// Max FIFO within a pair (`AZX_SPB_MAXFIFO`).
    pub const SPB_MAXFIFO: usize = 0x04;
    /// Register the SPB structure lives at on Skylake (`AZX_REG_SPB_BASE_ADDR`).
    pub const SPB_BASE_ADDR: usize = 0x700;

    /// DRSM control (`AZX_REG_DRSM_CTL`).
    pub const DRSM_CTL: usize = 0x4;
    /// First per-stream DPIB resume register (`AZX_DRSM_BASE`).
    pub const DRSM_BASE: usize = 0x08;
    /// Distance between them (`AZX_DRSM_INTERVAL`).
    pub const DRSM_INTERVAL: usize = 0x08;

    /// Multi-link capability header (`AZX_REG_ML_MLCH`).
    pub const ML_MLCH: usize = 0x00;
    /// Multi-link capability declaration (`AZX_REG_ML_MLCD`).
    pub const ML_MLCD: usize = 0x04;
    /// First link's registers (`AZX_ML_BASE`).
    pub const ML_BASE: usize = 0x40;
    /// Distance between links (`AZX_ML_INTERVAL`).
    pub const ML_INTERVAL: usize = 0x40;
    /// Link capabilities (`AZX_REG_ML_LCAP`).
    pub const ML_LCAP: usize = 0x00;
    /// Link control (`AZX_REG_ML_LCTL`).
    pub const ML_LCTL: usize = 0x04;
    /// Link output stream id valid (`AZX_REG_ML_LOSIDV`).
    pub const ML_LOSIDV: usize = 0x08;
    /// Link SDI identifier (`AZX_REG_ML_LSDIID`).
    pub const ML_LSDIID: usize = 0x0c;

    /// GTS registers base on Skylake (`AZX_REG_GTS_BASE`).
    pub const GTS_BASE: usize = 0x520;
    /// Processing pipe control (`AZX_REG_PP_PPCTL`).
    pub const PP_PPCTL: usize = 0x04;
    /// Processing pipe status (`AZX_REG_PP_PPSTS`).
    pub const PP_PPSTS: usize = 0x08;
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

/// Skylake/Broxton vendor-specific registers (`AZX_REG_VS_*`).
pub mod vs {
    /// `AZX_REG_VS_EM1`.
    pub const EM1: usize = 0x1000;
    /// `AZX_REG_VS_EM2`.
    pub const EM2: usize = 0x1030;
    /// `AZX_REG_VS_EM4L`: `bxt_reduce_dma_latency` keeps bits 20..22 only.
    pub const EM4L: usize = 0x1040;
    /// `AZX_REG_VS_LTRP`.
    pub const LTRP: usize = 0x1048;
    /// `AZX_REG_VS_D0I3C`.
    pub const D0I3C: usize = 0x104a;
    /// `AZX_REG_VS_PCE`.
    pub const PCE: usize = 0x104b;
    /// Per-stream DMA position in buffer base (`AZX_REG_VS_SDXDPIB_XBASE`).
    pub const SDXDPIB_XBASE: usize = 0x1084;
    /// Per-stream DMA position stride (`AZX_REG_VS_SDXDPIB_XINTERVAL`).
    pub const SDXDPIB_XINTERVAL: usize = 0x20;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offsets_match_linux() {
        assert_eq!(GCAP.offset, 0x00);
        assert_eq!(GCTL.offset, 0x08);
        assert_eq!(STATESTS.offset, 0x0e);
        assert_eq!(INTCTL.offset, 0x20);
        assert_eq!(INTSTS.offset, 0x24);
        assert_eq!(WALLCLK.offset, 0x30);
        assert_eq!(SSYNC.offset, 0x38);
        assert_eq!(CORBLBASE.offset, 0x40);
        assert_eq!(CORBWP.offset, 0x48);
        assert_eq!(CORBRP.offset, 0x4a);
        assert_eq!(CORBCTL.offset, 0x4c);
        assert_eq!(RIRBWP.offset, 0x58);
        assert_eq!(RINTCNT.offset, 0x5a);
        assert_eq!(RIRBCTL.offset, 0x5c);
        assert_eq!(RIRBSTS.offset, 0x5d);
        assert_eq!(IC.offset, 0x60);
        assert_eq!(IR.offset, 0x64);
        assert_eq!(IRS.offset, 0x68);
        assert_eq!(DPLBASE.offset, 0x70);
        assert_eq!(sd_base(0), 0x80);
        assert_eq!(sd_base(4), 0x100);
        assert_eq!(sd_base(7), 0x160);
        assert_eq!(sd::STS.offset, 0x03);
        assert_eq!(sd::LPIB.offset, 0x04);
        assert_eq!(sd::FORMAT.offset, 0x12);
        assert_eq!(sd::BDLPL.offset, 0x18);
    }

    #[test]
    fn maps_name_every_access() {
        use hw::regmap::lookup;
        let at = |off| lookup(HDA, off).map(|h| (h.reg.name, h.index));
        assert_eq!(at(0x48), Some(("CORBWP", 0)));
        assert_eq!(at(0x4a), Some(("CORBRP", 0)));
        assert_eq!(
            at(0x08),
            Some(("GCTL", 0)),
            "the dword row wins over GCTL_B"
        );
        assert_eq!(at(sd_base(4) + 0x03), Some(("SD_STS", 4)));
        assert_eq!(at(sd_base(5) + 0x18), Some(("SD_BDLPL", 5)));
        assert!(
            !lookup(HDA, 0x24).unwrap().reg.ordered,
            "INTSTS never publishes"
        );
        assert_eq!(SD_CTL.at(4, SD_STRIDE).offset, sd_base(4));
        assert_eq!(lookup(sd::SD, 0x12).unwrap().reg.name, "FORMAT");
        assert_eq!(lookup(sd::SD, 0x03).unwrap().reg.name, "STS");
        assert_eq!(lookup(sd::SD, 0x00).unwrap().reg.name, "CTL");
    }

    #[test]
    fn bits_match_linux() {
        assert_eq!(Gcap::OK64.mask(), 1);
        assert_eq!(Gcap::NSDO.mask(), 3 << 1);
        assert_eq!(Gcap::BSS.mask(), 31 << 3);
        assert_eq!(Gcap::ISS.mask(), 15 << 8);
        assert_eq!(Gcap::OSS.mask(), 15 << 12);
        assert_eq!(Gctl::UNSOL.mask(), 1 << 8);
        assert_eq!(Corbrp::RST.mask(), 1 << 15);
        assert_eq!(Rirbwp::RST.mask(), 1 << 15);
        assert_eq!(Irs::VALID.mask(), 1 << 1);
        assert_eq!(Irs::BUSY.mask(), 1);
        assert_eq!(Intctl::CIE.mask(), INT_CTRL_EN);
        assert_eq!(Intctl::GIE.mask(), INT_GLOBAL_EN);
        assert_eq!(Intctl::STREAMS.mask(), INT_ALL_STREAM);
        assert_eq!(SdCtl::STRM.mask(), 0xf << 20);
        assert_eq!(SdCtl::STRIPE.mask(), 3 << 16);
        assert_eq!(SdCtl::TP.mask(), 1 << 18);
        assert_eq!(SdCtl::DIR.mask(), 1 << 19);
        assert_eq!(
            SdSts::BCIS.mask() | SdSts::FIFOE.mask() | SdSts::DESE.mask(),
            SD_INT_MASK
        );
        assert_eq!(SdSts::FIFORDY.mask(), 0x20);
        assert_eq!(Rirbsts::IRQ.mask() | Rirbsts::OVERRUN.mask(), RIRB_INT_MASK);
        assert_eq!(STATESTS_INT_MASK, 0xff);
        assert_eq!(Dplbase::for_addr(0x1234_5680, true).0, 0x1234_5681);
        assert_eq!(Dplbase::for_addr(0x1234_56ff, false).0, 0x1234_5680);
    }
}

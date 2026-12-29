//! The two register blocks of an Intel audio DSP function, with the names
//! of Linux `sound/soc/sof/intel/{hda.h,mtl.h,lnl.h,shim.h}`:
//!
//! * [`HDA`]: BAR 0, the HD Audio controller as SOF drives it (global
//!   control, the capability list, interrupt control, the stream
//!   descriptor the code loader runs on, the vendor-specific D0i3 and
//!   power registers), typed with the layouts `halos-hda` shares through
//!   `hda-core` (re-exported here).
//! * [`DSP`]: BAR 4, the DSP itself: core control (`ADSPCS` on cAVS,
//!   `HFDSSCS`/`DSP2CXCTL` on ACE), interrupt status, the three IPC
//!   doorbell layouts, the ROM status register, and the SRAM windows the
//!   mailboxes live in.
//!
//! The capability structures BAR 0's linked list points at (processing
//! pipe, software position in buffer) sit at offsets learnt at run time;
//! [`pp`] and [`spb`] (from `hda-core`) give their registers relative to
//! the capability.

use hw::bitfield;

// ---------------------------------------------------------------------------
// BAR 0: HD Audio
// ---------------------------------------------------------------------------

// The HD Audio controller layouts (global capability, control and
// interrupt words, the stream descriptor block, the capability header and
// the processing pipe and SPIB structures, the Intel vendor-specific
// registers) are the ones `halos-hda` programs too; they live in `hda-core`
// (`include/sound/hda_register.h`, whose `SOF_HDA_*` copies `hda.h`
// keeps) and are re-exported here. The map below keeps SOF's names.
pub use hda_core::regs::{
    D0i3c, Em2, Gcap, Gctl, INT_CTRL_EN, INT_GLOBAL_EN, Intctl, Ppctl, SD_BASE, SD_INT_COMPLETE,
    SD_INT_MASK, SD_STRIDE, SdCtl, SdSts, pp, sd, sd_base, spb, vs,
};

/// `SOF_HDA_INT_ALL_STREAM`: the stream bits SOF clears and disables
/// (eight, where `halos-hda`'s `AZX_INT_ALL_STREAM` has thirty).
pub const INT_ALL_STREAM: u32 = 0xff;
/// `SOF_HDA_WAKESTS_INT_MASK`.
pub const WAKESTS_INT_MASK: u16 = (1 << 8) - 1;

/// Stream descriptors addressable (`SOF_HDA_PLAYBACK_STREAMS` +
/// `SOF_HDA_CAPTURE_STREAMS`).
pub const MAX_STREAMS: usize = 32;

hw::regs! {
    /// BAR 0 as SOF uses it (`hda.h`; `sound/hda_register.h`).
    pub map HDA {
        /// Global capabilities: the stream counts.
        SOF_HDA_GCAP: Gcap = 0x00;
        /// Global control.
        SOF_HDA_GCTL: Gctl = 0x08;
        /// `SOF_HDA_WAKESTS` (STATESTS), write one to clear.
        SOF_HDA_WAKESTS: u16 = 0x0e, unordered;
        /// `SOF_HDA_LLCH`: offset of the first capability structure
        /// (read as a dword, as Linux does).
        SOF_HDA_LLCH: u32 = 0x14;
        /// Interrupt control.
        SOF_HDA_INTCTL: Intctl = 0x20, unordered;
        /// Interrupt status.
        SOF_HDA_INTSTS: Intctl = 0x24, unordered;
        /// `SOF_HDA_RIRBSTS`.
        SOF_HDA_RIRBSTS: u8 = 0x5d, unordered;
        /// `SOF_HDA_ADSP_DPLBASE`.
        SOF_HDA_ADSP_DPLBASE: u32 = 0x70;
        /// `SOF_HDA_ADSP_DPUBASE`.
        SOF_HDA_ADSP_DPUBASE: u32 = 0x74;
        /// Stream status (stream 0's; `SD_STS` is inside `SD_CTL`'s dword).
        SD_STS: u8 = SD_BASE + 0x03, array(MAX_STREAMS, SD_STRIDE), unordered;
        /// Stream control: `RUN` starts the code loader's DMA.
        SD_CTL: SdCtl = SD_BASE, array(MAX_STREAMS, SD_STRIDE);
        /// Link position in buffer.
        SD_LPIB: u32 = SD_BASE + 0x04, array(MAX_STREAMS, SD_STRIDE);
        /// Cyclic buffer length.
        SD_CBL: u32 = SD_BASE + 0x08, array(MAX_STREAMS, SD_STRIDE);
        /// Last valid index.
        SD_LVI: u16 = SD_BASE + 0x0c, array(MAX_STREAMS, SD_STRIDE);
        /// FIFO size.
        SD_FIFOSIZE: u16 = SD_BASE + 0x10, array(MAX_STREAMS, SD_STRIDE);
        /// Stream format.
        SD_FORMAT: u16 = SD_BASE + 0x12, array(MAX_STREAMS, SD_STRIDE);
        /// BDL pointer, low.
        SD_BDLPL: u32 = SD_BASE + 0x18, array(MAX_STREAMS, SD_STRIDE);
        /// BDL pointer, high.
        SD_BDLPU: u32 = SD_BASE + 0x1c, array(MAX_STREAMS, SD_STRIDE);
        /// `HDA_VS_INTEL_EM2`.
        HDA_VS_INTEL_EM2: Em2 = vs::EM2;
        /// `HDA_VS_INTEL_LTRP`: the LTR guard band (`HDA_VS_INTEL_LTRP_GB_MASK`).
        HDA_VS_INTEL_LTRP: u8 = vs::LTRP;
        /// `SOF_HDA_VS_D0I3C` (cAVS).
        SOF_HDA_VS_D0I3C: D0i3c = vs::D0I3C, unordered;
        /// `MTL_HDA_VS_D0I3C` (ACE).
        MTL_HDA_VS_D0I3C: D0i3c = 0x1d4a, unordered;
    }
}

/// Configuration-space registers SOF touches (`hda.h`, `shim.h`).
pub mod cfg {
    /// `PCI_TCSEL` (also `PCI_PGCTL`): `hda_dsp_probe()` clears bits 2:0.
    pub const PCI_TCSEL: u16 = 0x44;
    /// The `TCSEL` bits cleared at probe.
    pub const PCI_TCSEL_MASK: u32 = 0x07;
    /// `PCI_PGCTL`.
    pub const PCI_PGCTL: u16 = 0x44;
    /// `PCI_PGCTL_ADSPPGD`: audio DSP power gating disabled.
    pub const PCI_PGCTL_ADSPPGD: u32 = 1 << 2;
    /// `PCI_CGCTL`.
    pub const PCI_CGCTL: u16 = 0x48;
    /// `PCI_CGCTL_MISCBDCGE_MASK`.
    pub const PCI_CGCTL_MISCBDCGE: u32 = 1 << 6;
    /// `PCI_CGCTL_ADSPDCGE`: audio DSP dynamic clock gating enable.
    pub const PCI_CGCTL_ADSPDCGE: u32 = 1 << 1;
}

// ---------------------------------------------------------------------------
// BAR 4: the DSP
// ---------------------------------------------------------------------------

bitfield! {
    /// `HDA_DSP_REG_ADSPCS`: per-core reset, stall, power (cAVS).
    pub struct Adspcs(u32) {
        /// `HDA_DSP_ADSPCS_CRST_MASK`: core reset, per core.
        CRST: [0..8],
        /// `HDA_DSP_ADSPCS_CSTALL_MASK`: core stall, per core.
        CSTALL: [8..16],
        /// `HDA_DSP_ADSPCS_SPA_MASK`: set power active, per core.
        SPA: [16..24],
        /// `HDA_DSP_ADSPCS_CPA_MASK`: current power active, per core.
        CPA: [24..32],
    }
}

bitfield! {
    /// `HDA_DSP_REG_ADSPIC` / `ADSPIS`.
    pub struct Adspi(u32) {
        /// `HDA_DSP_ADSPIC_IPC`.
        IPC: [0],
        /// `HDA_DSP_ADSPIC_CL_DMA`: the code-loader DMA (cAVS 1.5).
        CL_DMA: [1],
    }
}

bitfield! {
    /// `HIPCCTL` in every layout: the IPC interrupt enables.
    pub struct Hipcctl(u32) {
        /// `*_HIPCCTL_BUSY`: interrupt on a firmware message.
        BUSY: [0],
        /// `*_HIPCCTL_DONE`: interrupt when the firmware took ours.
        DONE: [1],
    }
}

bitfield! {
    /// `MTL_HFDSSCS`: the DSP subsystem power (ACE).
    pub struct Hfdsscs(u32) {
        /// `MTL_HFDSSCS_SPA_MASK`.
        SPA: [16],
        /// `MTL_HFDSSCS_CPA_MASK`.
        CPA: [24],
    }
}

bitfield! {
    /// `MTL_HFPWRCTL` / `PTL_HFPWRCTL2`.
    pub struct Hfpwrctl(u32) {
        /// `MTL_HFPWRCTL_WPDSPHPXPG`: power up the gated DSP-0 domain.
        WPDSPHPXPG: [0],
        /// `MTL_HfPWRCTL_WPIOXPG(x)`: I/O power domains.
        WPIOXPG: [8..16],
    }
}

bitfield! {
    /// `MTL_HFPWRSTS` / `PTL_HFPWRSTS2`.
    pub struct Hfpwrsts(u32) {
        /// `MTL_HFPWRSTS_DSPHPXPGS_MASK`.
        DSPHPXPGS: [0],
    }
}

bitfield! {
    /// `MTL_DSP2CXCTL_PRIMARY_CORE` (ACE).
    pub struct Dsp2cxctl(u32) {
        /// `..._SPA_MASK`.
        SPA: [0],
        /// `..._CPA_MASK`.
        CPA: [8],
        /// `..._OSEL`: owner of the IP and shim registers (2: host).
        OSEL: [24..26],
    }
}

bitfield! {
    /// The interrupt-enable word `MTL_HFINTIPPTR` points at.
    pub struct IrqInten(u32) {
        /// `MTL_IRQ_INTEN_L_HOST_IPC_MASK`.
        HOST_IPC: [0],
        /// `MTL_IRQ_INTEN_L_SOUNDWIRE_MASK`.
        SOUNDWIRE: [6],
    }
}

/// `MTL_HFINTIPPTR_PTR_MASK`.
pub const HFINTIPPTR_PTR_MASK: u32 = (1 << 21) - 1;
/// `MTL_DSP_IRQSTS`: the status word, relative to the pointer.
pub const MTL_DSP_IRQSTS: usize = 0x20;
/// `MTL_DSP_IRQSTS_IPC`.
pub const MTL_DSP_IRQSTS_IPC: u32 = 1 << 0;

/// `SRAM_WINDOW_OFFSET(x)` (cAVS).
#[must_use]
pub const fn sram_window(x: u32) -> u32 {
    0x80000_u32.wrapping_add(x.wrapping_mul(0x20000))
}

/// `skl_dsp_ipc_get_window_offset()`: `SRAM_MEMORY_WINDOW_BASE + 0x2000 * x`
/// (Skylake, Kabylake).
#[must_use]
pub const fn skl_sram_window(x: u32) -> u32 {
    0x8000_u32.wrapping_add(x.wrapping_mul(0x2000))
}

/// `MTL_SRAM_WINDOW_OFFSET(x)` (ACE).
#[must_use]
pub const fn mtl_sram_window(x: u32) -> u32 {
    0x18_0000_u32.wrapping_add(x.wrapping_mul(0x8000))
}

/// Where the uplink mailbox sits in SRAM window 0 on every chip.
pub const MBOX_UPLINK_IN_WINDOW: u32 = 0x1000;
/// `HDA_DSP_MBOX_UPLINK_OFFSET` (cAVS).
pub const HDA_DSP_MBOX_UPLINK_OFFSET: u32 = 0x81000;
/// `MTL_DSP_MBOX_UPLINK_OFFSET` (ACE).
pub const MTL_DSP_MBOX_UPLINK_OFFSET: u32 = mtl_sram_window(0) + 0x1000;

/// `HDA_DSP_PANIC_OFFSET(x)`: where an IPC3 panic doorbell's extension
/// says the oops is.
#[must_use]
pub const fn panic_offset(ext: u32) -> u32 {
    (ext & 0x00ff_ffff) + sram_window(0)
}

/// `SSP_SSC1_OFFSET`.
pub const SSP_SSC1_OFFSET: usize = 0x4;
/// `SSP_DEV_MEM_SIZE`.
pub const SSP_DEV_MEM_SIZE: usize = 0x1000;
/// `SSP_SET_CBP_CFP`: clock and frame consumer.
pub const SSP_SET_CBP_CFP: u32 = (1 << 25) | (1 << 24);

/// `SOF_HDA_ADSP_LOADER_BASE`: Skylake's code-loader DMA stream descriptor
/// in BAR 4 (laid out as an HD Audio stream descriptor: [`sd`] offsets).
pub const CL_SD_BASE: usize = 0x80;
/// `SOF_DSP_REG_CL_SPBFIFO`: its software position in buffer.
pub const CL_SPBFIFO: usize = CL_SD_BASE + 0x20;
/// `HDA_CL_SPBFIFO_SPBFCCTL_SPIBE_MASK`.
pub const CL_SPBFCCTL_SPIBE: u32 = 1;

hw::regs! {
    /// BAR 4, the DSP (`hda.h`, `mtl.h`, `lnl.h`). The cAVS and ACE rows
    /// coexist: a chip uses the rows its [`ChipInfo`](crate::ChipInfo)
    /// names.
    pub map DSP {
        /// `HDA_DSP_REG_ADSPCS` (cAVS).
        HDA_DSP_REG_ADSPCS: Adspcs = 0x04;
        /// `HDA_DSP_REG_ADSPIC`.
        HDA_DSP_REG_ADSPIC: Adspi = 0x08, unordered;
        /// `HDA_DSP_REG_ADSPIS`.
        HDA_DSP_REG_ADSPIS: Adspi = 0x0c, unordered;
        /// `HDA_DSP_REG_ADSPIC2`.
        HDA_DSP_REG_ADSPIC2: u32 = 0x10, unordered;
        /// `HDA_DSP_REG_ADSPIS2`.
        HDA_DSP_REG_ADSPIS2: u32 = 0x14, unordered;
        /// `HDA_DSP_REG_HIPCT`: firmware to host (cAVS 1.5).
        HDA_DSP_REG_HIPCT: u32 = 0x40;
        /// `HDA_DSP_REG_HIPCTE`.
        HDA_DSP_REG_HIPCTE: u32 = 0x44;
        /// `HDA_DSP_REG_HIPCI`: host to firmware.
        HDA_DSP_REG_HIPCI: u32 = 0x48;
        /// `HDA_DSP_REG_HIPCIE`.
        HDA_DSP_REG_HIPCIE: u32 = 0x4c;
        /// `HDA_DSP_REG_HIPCCTL`.
        HDA_DSP_REG_HIPCCTL: Hipcctl = 0x50, unordered;
        /// Skylake's code-loader DMA status (`HDA_CL_DMA_SD_INT_COMPLETE`,
        /// write one to clear; inside `SD_CTL`'s dword).
        HDA_CL_SD_STS: u8 = CL_SD_BASE + 0x03, unordered;
        /// Its stream control (`SOF_HDA_ADSP_LOADER_BASE` in BAR 4,
        /// `hda-loader-skl.c`): `RUN` starts the DMA.
        HDA_CL_SD_CTL: SdCtl = CL_SD_BASE;
        /// Its link position in buffer.
        HDA_CL_SD_LPIB: u32 = CL_SD_BASE + 0x04, unordered;
        /// Its cyclic buffer length.
        HDA_CL_SD_CBL: u32 = CL_SD_BASE + 0x08;
        /// Its last valid index.
        HDA_CL_SD_LVI: u16 = CL_SD_BASE + 0x0c;
        /// Its FIFO size.
        HDA_CL_SD_FIFOSIZE: u16 = CL_SD_BASE + 0x10, unordered;
        /// Its format.
        HDA_CL_SD_FORMAT: u16 = CL_SD_BASE + 0x12;
        /// Its BDL pointer, low (`HDA_CL_SD_BDLPLBA`).
        HDA_CL_SD_BDLPL: u32 = CL_SD_BASE + 0x18;
        /// Its BDL pointer, high (`HDA_CL_SD_BDLPUBA`).
        HDA_CL_SD_BDLPU: u32 = CL_SD_BASE + 0x1c;
        /// `SOF_HDA_ADSP_REG_CL_SPBFIFO_SPBFCH`.
        SOF_HDA_ADSP_REG_CL_SPBFIFO_SPBFCH: u32 = CL_SPBFIFO, unordered;
        /// `SOF_HDA_ADSP_REG_CL_SPBFIFO_SPBFCCTL`: `SPIBE` (bit 0).
        SOF_HDA_ADSP_REG_CL_SPBFIFO_SPBFCCTL: u32 = CL_SPBFIFO + 0x4;
        /// `SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB`: how far the DMA may read; a
        /// write hands the ROM a filled buffer.
        SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB: u32 = CL_SPBFIFO + 0x8;
        /// `SOF_HDA_ADSP_REG_CL_SPBFIFO_MAXFIFOS`.
        SOF_HDA_ADSP_REG_CL_SPBFIFO_MAXFIFOS: u32 = CL_SPBFIFO + 0xc, unordered;
        /// `CNL_DSP_REG_HIPCTDR`: firmware to host (cAVS 1.8+).
        CNL_DSP_REG_HIPCTDR: u32 = 0xc0;
        /// `CNL_DSP_REG_HIPCTDA`.
        CNL_DSP_REG_HIPCTDA: u32 = 0xc4;
        /// `CNL_DSP_REG_HIPCTDD`.
        CNL_DSP_REG_HIPCTDD: u32 = 0xc8;
        /// `CNL_DSP_REG_HIPCIDR`: host to firmware.
        CNL_DSP_REG_HIPCIDR: u32 = 0xd0;
        /// `CNL_DSP_REG_HIPCIDA`.
        CNL_DSP_REG_HIPCIDA: u32 = 0xd4;
        /// `CNL_DSP_REG_HIPCIDD`.
        CNL_DSP_REG_HIPCIDD: u32 = 0xd8;
        /// `CNL_DSP_REG_HIPCCTL`.
        CNL_DSP_REG_HIPCCTL: Hipcctl = 0xe8, unordered;
        /// `MTL_HFDSSCS` (ACE).
        MTL_HFDSSCS: Hfdsscs = 0x1000;
        /// `MTL_HFINTIPPTR`.
        MTL_HFINTIPPTR: u32 = 0x1108;
        /// `MTL_DSP_REG_HfHIPCIE`.
        MTL_DSP_REG_HFHIPCIE: u32 = 0x1140, unordered;
        /// `MTL_DSP_REG_HfSNDWIE`.
        MTL_DSP_REG_HFSNDWIE: u32 = 0x114c, unordered;
        /// `MTL_HFPWRCTL`.
        MTL_HFPWRCTL: Hfpwrctl = 0x1d18;
        /// `MTL_HFPWRSTS`.
        MTL_HFPWRSTS: Hfpwrsts = 0x1d1c;
        /// `PTL_HFPWRCTL2`.
        PTL_HFPWRCTL2: Hfpwrctl = 0x1d20;
        /// `PTL_HFPWRSTS2`.
        PTL_HFPWRSTS2: Hfpwrsts = 0x1d24;
        /// The SSP ports' `SSC1` (APL: base `0x2000`, six ports).
        APL_SSP_SSC1: u32 = 0x2000 + SSP_SSC1_OFFSET, array(6, SSP_DEV_MEM_SIZE);
        /// `HDA_DSP_SRAM_REG_ROM_STATUS_SKL`.
        HDA_DSP_SRAM_REG_ROM_STATUS_SKL: u32 = 0x8000;
        /// The rest of the Skylake SRAM windows (`SRAM_MEMORY_WINDOW_BASE`,
        /// `skl.c`): mailboxes, never host memory.
        SKL_SRAM_WINDOWS: u32 = 0x8004, region, unordered;
        /// The SSP ports' `SSC1` (CNL+: base `0x10000`).
        CNL_SSP_SSC1: u32 = 0x10000 + SSP_SSC1_OFFSET, array(6, SSP_DEV_MEM_SIZE);
        /// `MTL_DSP_REG_HFIPCXTDR`: firmware to host (ACE).
        MTL_DSP_REG_HFIPCXTDR: u32 = 0x0007_3200;
        /// `MTL_DSP_REG_HFIPCXTDA`.
        MTL_DSP_REG_HFIPCXTDA: u32 = 0x0007_3204;
        /// `MTL_DSP_REG_HFIPCXIDR`: host to firmware.
        MTL_DSP_REG_HFIPCXIDR: u32 = 0x0007_3210;
        /// `MTL_DSP_REG_HFIPCXIDA`.
        MTL_DSP_REG_HFIPCXIDA: u32 = 0x0007_3214;
        /// `MTL_DSP_REG_HFIPCXCTL`.
        MTL_DSP_REG_HFIPCXCTL: Hipcctl = 0x0007_3228, unordered;
        /// `MTL_DSP_REG_HFIPCXTDDY`.
        MTL_DSP_REG_HFIPCXTDDY: u32 = 0x0007_3300;
        /// `MTL_DSP_REG_HFIPCXIDDY`.
        MTL_DSP_REG_HFIPCXIDDY: u32 = 0x0007_3380;
        /// `HDA_DSP_SRAM_REG_ROM_STATUS`: window 0's FSR (cAVS).
        HDA_DSP_SRAM_REG_ROM_STATUS: u32 = 0x80000;
        /// `HDA_DSP_SRAM_REG_ROM_ERROR` / `FW_STATUS`.
        HDA_DSP_SRAM_REG_ROM_ERROR: u32 = 0x80004;
        /// `HDA_DSP_SRAM_REG_FW_TRACEP`.
        HDA_DSP_SRAM_REG_FW_TRACEP: u32 = 0x80008;
        /// The rest of the cAVS SRAM windows: mailboxes, never host memory.
        HDA_DSP_SRAM_WINDOWS: u32 = 0x8000c, region, unordered;
        /// `LNL_DSP_REG_HFDSC`: core 0 status (ACE 2.0+).
        LNL_DSP_REG_HFDSC: u32 = 0x0016_0200;
        /// `LNL_DSP_REG_HFDEC`: core 0 error.
        LNL_DSP_REG_HFDEC: u32 = 0x0016_0204;
        /// `MTL_DSP_REG_HFFLGPXQWY`: core 0 status (ACE 1.x).
        MTL_DSP_REG_HFFLGPXQWY: u32 = 0x0016_3200;
        /// `MTL_DSP_REG_HFFLGPXQWY_ERROR`.
        MTL_DSP_REG_HFFLGPXQWY_ERROR: u32 = 0x0016_3204;
        /// `MTL_DSP2CXCAP_PRIMARY_CORE`.
        MTL_DSP2CXCAP_PRIMARY_CORE: u32 = 0x0017_8d00;
        /// `MTL_DSP2CXCTL_PRIMARY_CORE`.
        MTL_DSP2CXCTL_PRIMARY_CORE: Dsp2cxctl = 0x0017_8d04;
        /// The ACE SRAM windows (`MTL_SRAM_WINDOW_OFFSET(0)` on).
        MTL_SRAM_WINDOWS: u32 = 0x0018_0000, region, unordered;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn m(f: hw::bits::Field<u32>) -> u32 {
        f.mask()
    }

    /// Positions against the `#define`s.
    #[test]
    fn fields_match_linux() {
        // HDA_DSP_ADSPCS_*_MASK(cm) = cm << shift.
        assert_eq!(m(Adspcs::CRST), 0xff);
        assert_eq!(m(Adspcs::CSTALL), 0xff << 8);
        assert_eq!(m(Adspcs::SPA), 0xff << 16);
        assert_eq!(m(Adspcs::CPA), 0xff << 24);
        assert_eq!(m(Hipcctl::BUSY), 1);
        assert_eq!(m(Hipcctl::DONE), 2);
        assert_eq!(m(Hfdsscs::SPA), 1 << 16);
        assert_eq!(m(Hfdsscs::CPA), 1 << 24);
        assert_eq!(m(Dsp2cxctl::CPA), 1 << 8);
        assert_eq!(m(Dsp2cxctl::OSEL), 3 << 24);
        assert_eq!(SOF_HDA_VS_D0I3C.offset, 0x104a);
        assert_eq!(MTL_HDA_VS_D0I3C.offset, 0x1d4a);
        assert_eq!(MTL_DSP_MBOX_UPLINK_OFFSET, 0x0018_1000);
        assert_eq!(sram_window(1), 0xa0000);
        assert_eq!(mtl_sram_window(2), 0x0019_0000);
        assert_eq!(panic_offset(0xff00_1234), 0x81234);
    }

    #[test]
    fn maps_name_accesses() {
        use hw::regmap::lookup;
        assert_eq!(
            lookup(DSP, 0x8_1000).unwrap().reg.name,
            "HDA_DSP_SRAM_WINDOWS"
        );
        assert!(!lookup(DSP, 0x8_1000).unwrap().reg.ordered);
        assert_eq!(
            lookup(DSP, 0x16_0200).unwrap().reg.name,
            "LNL_DSP_REG_HFDSC"
        );
        assert_eq!(lookup(DSP, 0x18_8000).unwrap().reg.name, "MTL_SRAM_WINDOWS");
        assert_eq!(lookup(DSP, 0x1_2004).unwrap().index, 2);
        assert_eq!(lookup(HDA, 0xa0).unwrap().index, 1);
        assert_eq!(lookup(HDA, 0xa3).unwrap().reg.name, "SD_STS");
    }
}

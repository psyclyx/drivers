//! # halos-hda-core
//!
//! Register-level logic shared by the Intel High Definition Audio hosts:
//! the HD Audio controller driver (`halos-hda`) and the Sound Open Firmware
//! host for Intel audio DSPs (`halos-sof`), which programs the same
//! controller in BAR 0 to load its firmware. Linux shares this as
//! `include/sound/hda_register.h` and `sound/hda/core/ext/` (the
//! `hdac_ext` capability parsing); SOF copies the layouts under
//! `SOF_HDA_*` names in `sound/soc/sof/intel/hda.h`. A *family* crate: it
//! depends on `hw` and `hda-spec` only, and only those two drivers depend
//! on it.
//!
//! ## Modules, one per concern
//!
//! | Module | Contents | Used by |
//! |--------|----------|---------|
//! | [`regs`] | `GCAP`, `GCTL`, `INTCTL`/`INTSTS` layouts; the stream descriptor block ([`regs::sd`], [`regs::sd_base`], `SdCtl`, `SdSts`); the capability header, ids and the processing pipe, SPIB, DRSM and multi-link registers; the Intel vendor-specific offsets, `EM2` and `D0I3C` | both |
//! | [`caps`] | [`Caps`]: the walk of the `LLCH` capability list | sof |
//! | [`stream`] | the stream descriptor steps both hosts take identically: BDL pointer set and clear, status acknowledge, cleanup | both |
//!
//! Pure codecs of the specification (the BDL entry, the stream format
//! word) are `hda-spec`'s. Each driver keeps its own `hw::regs!` map of
//! BAR 0 with its own Linux names, typed with these layouts, so a trace
//! of either reads as its Linux source does.
//!
//! ## What is not here, and why
//!
//! The stream reset, run and stop sequences, the link reset, and the
//! interrupt enable/disable loops are each driver's: Linux has two
//! implementations of each (`snd_hdac_stream_reset()` /
//! `hda_dsp_stream_reset()`, `snd_hdac_bus_enter_link_reset()` /
//! `hda_dsp_ctrl_link_reset()`), and they differ in register access width
//! (byte versus dword `SD_CTL`/`GCTL` updates), in whether an unchanged
//! value is rewritten, in their waits' conditions and in what a timeout
//! means (logged and ignored versus a failed boot). One shared sequence
//! would change the register traffic of at least one driver.
//!
//! ## Effects
//!
//! Every function takes the narrowest bound: a register handle `&M` with
//! `M: Mmio`. Nothing here waits, logs, allocates or holds state.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod caps;
pub mod regs;
pub mod stream;

#[cfg(kani)]
mod proofs;

pub use caps::Caps;

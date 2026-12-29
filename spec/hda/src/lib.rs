//! # halos-hda-spec
//!
//! The Intel High Definition Audio codecs every HD Audio host shares,
//! whatever drives the controller: the 16-byte buffer descriptor list
//! entry a stream's DMA engine walks and the 16-bit stream format word
//! written to `SDnFMT` (and sent to a converter with `SET_STREAM_FORMAT`).
//! The HD Audio controller driver (`halos-hda`) builds PCM BDLs and formats
//! with them; the Sound Open Firmware host (`halos-sof`) builds its
//! code-loader BDL with the same entry codec; device models decode with
//! the same code.
//!
//! Names and values follow the HD Audio specification 1.0a and Linux
//! (`include/sound/hda_verbs.h`, `sound/hda/core/stream.c`,
//! `sound/hda/core/device.c`).
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`bdl`] | the 16-byte buffer descriptor ([`BdlEntry`]), alignment and size limits |
//! | [`format`] | the stream format word ([`StreamFormat`]): rate base/multiplier/divisor, bits, channels, as `snd_hdac_stream_format` computes it; Linux's `rate_bits[]` |
//!
//! What is **not** here: the controller's registers and the stream
//! descriptor sequences are `halos-hda-core`'s (`drivers/sound/hda-core`,
//! a family crate: a spec crate holds no device registers); the CORB
//! verbs, RIRB responses and codec parameter decoders stay in
//! `halos-hda`'s `wire`, the only crate that talks to codecs.
//!
//! ## Who owns what
//!
//! Nothing here owns anything: every type is `Copy` data and every
//! function is pure and `const` where it can be.
//!
//! ## Verification
//!
//! Every encoder has a decoder; the two are property-tested and
//! Kani-proved to round-trip (`src/proofs.rs`).

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod bdl;
pub mod format;

#[cfg(kani)]
mod proofs;

pub use bdl::{BDL_ALIGN, BDL_ENTRY_SIZE, BDL_IOC, BDL_MAX_ENTRIES, BdlEntry};
pub use format::{RATE_TABLE, RateEntry, StreamFormat};

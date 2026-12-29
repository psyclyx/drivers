# halos-hda-spec (`hda_spec`)

The Intel High Definition Audio codecs every HD Audio host shares: the
16-byte buffer descriptor list entry a stream's DMA engine walks and the
16-bit stream format word (`SDnFMT`, and `SET_STREAM_FORMAT` to a
converter). `no_std`, `#![forbid(unsafe_code)]`, no allocation, depends on
`hw` only (for `bitfield!`).

Lifted out of `halos-hda`'s `wire/` and `halos-sof`'s `wire::bdl` in
cohesion pass 5, so the HD Audio controller driver (`halos-hda`), the Sound
Open Firmware host (`halos-sof`, whose code loader builds a BDL over its
firmware image) and their models encode and decode with one copy. The
package is `halos-hda-spec` and the lib `hda_spec` because the driver owns
the lib name `hda`; the directory is `spec/hda`.

## Scope

| Module | Contents | Linux |
|--------|----------|-------|
| `bdl` | `BdlEntry` (address, length, IOC) and its little-endian 16 bytes; `BDL_ALIGN` (128), `BDL_ENTRY_SIZE`, `BDL_IOC`, `BDL_MAX_ENTRIES` (256: `LVI` is 8 bits) | `setup_bdle()` (`sound/hda/core/stream.c`), `struct sof_intel_dsp_bdl`, `hda_setup_bdle()` (`sound/soc/sof/intel/hda-stream.c`) |
| `format` | `StreamFormat` (`AC_FMT_*` fields), `pcm`/`spdif` constructors, decoders (channels, bits, rate, frame and byte rates), `RATE_TABLE` (`rate_bits[]`), `is_supported`, `supported_rates` | `snd_hdac_stream_format()`, `snd_hdac_spdif_stream_format()`, `snd_hdac_is_supported_format()`, `rate_bits[]` (`sound/hda/core/device.c`), `AC_FMT_*` (`include/sound/hda_verbs.h`) |

How a buffer is split into entries is each driver's: periods and segments
(`halos-hda`'s `build_bdl`), two halves of a contiguous image (`halos-sof`'s
`cl_plan`).

### Not here

* Registers. A spec crate holds no device registers; the controller and
  stream descriptor layouts and the steps both hosts share are
  `halos-hda-core` (`drivers/sound/hda-core`).
* CORB verbs, RIRB responses, codec parameters, pin configurations and
  control payloads: HD Audio specification codecs too, but only
  `halos-hda` talks to codecs (SOF's codecs are out of its scope), so they
  stay in `halos-hda`'s `wire/` until a second host needs them.

## Verification

| Component | Tier | Evidence |
|-----------|------|----------|
| `bdl` | T3 | Kani `bdl_entry_roundtrip` (every entry round-trips), `bdl_entry_bytes_layout` (any 16 bytes decode to an entry that re-encodes them up to the reserved flag bits); proptest `roundtrip` with the byte positions; a pinned entry |
| `format` | T3 | Kani `stream_format_roundtrip` (`pcm` accepts exactly what `snd_hdac_stream_format` accepts and decodes back; `rate()` is base·mult/div for all 65536 words); proptests `roundtrip`, `rate_formula_total`, `format_matches_linux` (against a shadow of `rate_bits[]`, with the S/PDIF form); Linux values pinned, QEMU's `hda-duplex` rate set |
| everything | T0 | `forbid(unsafe_code)`, clippy clean, `wasm32-unknown-unknown` and `x86_64-unknown-none` builds in `scripts/check.sh` |

Counts: 6 unit tests (4 of them proptests), 3 Kani harnesses
(`scripts/kani.sh -p hda-spec`).

## Known gaps

* `StreamFormat` covers PCM and the S/PDIF non-audio bit; the HDMI/DP
  multi-stream and channel-allocation encodings are not modelled.

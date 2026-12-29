# halos-cirrus-dsp

## Scope and Linux sources

A family crate shared by the CS35L41 and CS40L26 drivers. It implements
the HALO parts of [wmfw.h and wm_adsp.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/amplifiers/snd_soc_wm_adsp)
and [cl_dsp.c and cl_dsp.h](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/amplifiers/cs40l26).
The memory windows are from `cs35l41.h` and `cs40l26.h`.

## Layout and integration

`wire` validates WMFW v3 programs, variable-length algorithm descriptors
and WMDR v1 tuning. `memory` checks destinations in packed and unpacked
RAM. Program offsets use DSP words, tuning offsets use bytes. `loader`
validates a complete file before writing it. It reads a terminated HALO
algorithm table into caller storage and uses it to resolve control names
and coefficient destinations. CS40L26 uses the low 16 bits of algorithm
IDs and checks coefficient major versions.

Drivers implement `Transport` over their own register bus and carry
the original bus errors. Keep reset, DSP run and mailbox sequencing
with the chip driver. Supply trusted firmware bytes externally. Discard
the directory after each reset.

After a stable RAM write, use `Transport::mismatch` for readback. It
validates the whole address span, compares bounded bursts and identifies
the first different register. The top byte may differ for unpacked X
or Y. All bits count for packed words. Only read controls permitted by
the image. Skip verification of volatile data and command ports.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Arithmetic and decoding | T1/T3 | Proptests and six Kani harnesses for control permissions, RAM readback, space codes, algorithm decoding, window and burst bounds |
| Image traversal | T1 | Metadata fuzz cases, truncation at every byte, malformed nested lengths and whole-file preflight |
| Loader and transport | T2 through clients | Sparse RAM, I²C and SPI framing, terminated directory reads, control lookup, ordinary writes, acknowledged events, tuning and lost-device tests |

Fourteen tests. Debug x86-64 futures over the memory model occupy 176
bytes for download, 248 for discovery and 200 for `mismatch`. The WASI example resolves
and tunes a synthetic gain control. The model's `mapped` module also
supports per-register removal sweeps without a physical bus controller.
`mapped::sweep` runs both probe audits before repeating the exercise with
removal after each word. `PauseAfter` lets both clients cancel a pending
completion after the target has processed a read or write. Use
`Fault::DropAfter` to suppress one selected write of a register sequence.
`Memory::commit` reports whether a write reached the target, including
when writing the existing value would trigger a hardware side effect.
Benchmarks belong to the consuming drivers.

## Known gaps

No absolute register-write blocks, older ADSP formats, signature
checking or file retrieval. Authentication and the policy for choosing
an image are external. The model stores payloads without executing
HALO instructions or aliasing packed and unpacked memory.

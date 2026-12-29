# halos-gs-mailbox

## Scope and Linux files

Two banks of sixteen doorbells with a shared payload window. The layouts
used by the [Whitechapel mailbox](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/aoc/mailbox-wc.c)
and [GSA command transport](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/gsa/gsa_mbox.c)
use opposite directions and different payload lengths. The
[DBGC firmware transport](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-adv-tracer.c)
also uses this doorbell layout. Bind its receive flags with
`with_receive_half` and access separately assigned payloads via
`registers()`.

## Integration

Use one `Mailbox` for each physical register window. Enable a receive
mask, then submit payloads with `send` or coalescible notifications with
`notify`. Take a snapshot in the owner or use bounded polling. Preserve
the previous mask on suspend. A single shared data window requires
serialization across channels and through completion of a request and
its response. The client supplies the memory barrier implementation.

An AoC mailbox wake can be decoded before dispatch with
`shared_word(hal, 0)` on the port identified by the PMU. This leaves
pending flags and their payload intact, even for an all-ones service ID.
See `../exynos-pinctrl/tests/wake.rs` for the suspend sequence.

## Verification and gaps

T1 arbitrary payloads and channels. T2 masking, echo, suspend, timeouts,
backpressure, interrupt coalescing, audit and removal on every access.
Seven tests. Send and receive futures measure 336 and 288 bytes in debug
x86-64. T3 proofs check channel masks and receive flag placement. `gs_mailbox_wasm_demo` runs
loopback. Model testing only.

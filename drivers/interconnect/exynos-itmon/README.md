# halos-exynos-itmon

Samsung ITMON v2 interconnect monitor for Zuma. The register interface,
monitor topology and return paths follow the LineageOS
[Zuma ITMON driver](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/zuma-itmon.c).
The topology tables retain the Samsung GPL-2.0-or-later license.

## Integration

Bind a powered register window per `Group`. Program overrides with
`set` before `start`. By default the first start retains existing errors
for the consumer. Use `configure(h, true)` first to discard old logs.
Suspend quiesces the monitor before power is removed. Resume restores
the address window, protocol checks, target timers and reporting masks.
If a control readback fails, mask the parent IRQ and use `start` to replay
the previous confirmed settings.

Each IRQ view consumes one seven-word log. Drain while pending with a
bounded budget. Linux uses 64 entries per pass. The driver preserves the
raw log, resolves initiators and targets within the correct path and
decodes CPU attribution, burst geometry, addresses and identifiers. The
caller owns system-wide policy, error-rate limits, crash logging and
decisions about disabling individual detectors.

Enable freeze only on banks with transaction RAM. Inspect up to 128 read
and 64 write slots per indicated bank. The hardware selection uses the
raw bank bit. Optional attribution follows the Linux bit-to-timer
conversion and returns no name for an unknown mapping. Client lookup
normalizes the HIS1, CS and TMR spellings to the matching initiator names.
The global fixed-detection bit follows the reference enable routine.

## Verification

T1 checks all 127 physical detectors, register slot uniqueness and both
record layouts. T2 covers all ten groups, cross-bank errors, protocol
masks, FIFO delivery, optional captures, 48-bit range boundaries, dropped
writes, power replay and a 130-access removal sweep. T3 checks capture
indices, address windows, timers and transaction decoding in Kani.
The WASI demo handles a CPU-to-codec timeout. No physical tests.

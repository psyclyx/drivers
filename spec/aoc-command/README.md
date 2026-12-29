# halos-aoc-command

Google AoC service container and command headers. Based on
[`aoc-interface-zuma.h`](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc-interface-zuma.h)
and its `AocCmdHdrSet` and `AocCmdNoAckHdrSet` helpers.

Parse the four-byte little-endian container prefix for type dispatch.
The eight-byte command header adds a service-local ID and signed result.
`Packet` borrows the exact command body. `Header::matches` compares ID
and counter for replies on the same endpoint. The caller allocates
counters, serializes each endpoint and checks command-specific lengths.
Queue slot headers and service contents belong to their respective layers.

`Lane` identifies wake-capable and non-wake channel services.
`clock::Clock` applies the AP counter offset before the platform divider.
The [Linux clock reader](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc.c)
uses unsigned subtraction in `sys_tick_to_aoc_tick`. Use `wrapping` for
that operation. For a linear epoch use `checked` to interpret offset bits
as two's complement and reject underflow or overflow. `Stamp::to_host`
converts tick deltas using the AoC frequency supplied by the caller.
For a hub whose timer starts at tick zero, `Stamp::host_offset` also
returns the signed host offset in nanoseconds required by
[CHRE](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/host/hal_generic/common/chre_connection.h).

The [control service](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/aoc/aoc_control_dev.c)
uses `control::Request` for heap mappings, deep sleep and system idle
transitions, fingerprint clock selection, frequency, firmware versions
and statistics. Command and no-ack counters progress independently.
A clock selection carries a command header even though Linux waits
only for publication. AP transitions use no-ack headers.

Use `Request::reply` with the exact pending request and counter. It
checks the service-specific widths, echoed input fields and signed
status. A mapping ACK may be header-only or echo the complete packed
request. Statistics retain their full counter widths and fixed-length
names. The standard AAudio service names and offload limit describe
firmware ABI constants. [google-aoc](../../drivers/platform/google-aoc)
owns the actual service binding and allocation state.

Fourteen tests cover packed vectors, wrong sizes, counter boundaries,
randomized round trips, signed rejections, activity counters and the
Linux unsigned conversion. Seven Kani harnesses cover size, header
round trips, arbitrary short packets, signed epochs, tick rounding,
grant bounds and map acknowledgment identity. The codec performs no I/O.

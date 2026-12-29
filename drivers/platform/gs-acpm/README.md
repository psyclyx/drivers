# halos-gs-acpm

Google ACPM mailbox and SRAM queues, based on the firmware ABI in
LineageOS `android_kernel_google_gs-6.1_google-modules`,
`soc/gs/drivers/soc/google/acpm/{acpm_ipc.c,acpm.c,fw_header}`
and `include/soc/google/acpm_ipc_ctrl.h`.

## Integration

Supply the two mappings and the firmware framework offset and SRAM
size. Start once the framework has populated the directory. Each
descriptor gives a hardware ID, byte width, queue or buffer delivery,
and initial polling mode. The host sends through firmware RX and
receives through firmware TX. Indices and descriptors are byte offsets
from SRAM base. A descriptor with an invalid range, cursor, duplicate
ID or overlapping regions prevents activation.

Borrow a channel specifying its word count. The driver owns bits
16 through 21 of the header on command channels. Keep the `Tag`
returned by `submit` and use `take` to handle out-of-order replies.
The single-call `ipc::Rpc` interface is for dedicated synchronous
services. It retires cancelled or timed-out requests separately.
A timeout can mean that firmware executed a command, so callers
should reconcile state before retrying writes.

Use `take_irq` and `on_irq` together and drain queue channels until
empty. Single-buffer channels deliver the latest sample. On shutdown,
drain outstanding transactions before returning the IRQ mask. After
an external reset, drop old buffer regions and IRQ handles and call
`after_reset` before rediscovering services.

## Power statistics

`Controller::flexpmu` reads sleep counters, MIF requests and raw
diagnostic lines from the [FlexPMU export](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/acpm/acpm_flexpmu_dbg.c).
Use `flush` before coordinating system idle and `flushed` under the final
entry lock to check for new work. `Controller::snapshot` reads any of
the five [power statistics tables](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/acpm/power_stats.c)
into caller-owned space. `Table::scratch` returns the number of words
needed. Two identical samples are required. A mutation fault in the
model exercises both convergence and the comparison limit.

The [Zuma firmware ABI](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/acpm/fw_header/acpm_power_stats.h)
uses 20 frequency bins and nine physical core slots. The five sizes and
the 416-byte histogram stride were checked with an AArch64 C compiler.
Supply the current firmware tick and counter frequency for live intervals.
These reads are synchronous. There is no export for the kernel's own
runtime-domain accounting.

## Firmware logs

Keep one `log::Cursor` per normal and preemption ring. As in
[acpm_ipc.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/acpm/acpm_ipc.c),
the host has independent local read positions. Both rings use the
firmware's entry stride. On a firmware error interrupt, sample the
preemption ring. Poll normal entries as required by the platform's
logging policy. Each `read_log` returns at most the entries present at
the first producer sample. Discard the output on error. Keep up with
the producer because the firmware ABI cannot distinguish an empty
queue from a complete lap.

`Record` preserves three raw arguments or a 56-bit tick, text offset
and argument. Its nanoseconds use the Linux 20,345 ps period with a
split multiply to avoid overflow at long uptimes. Copy strings with
`log_text` into a bounded byte slice. Treat them as data. Before WFI,
quiesce writers and use `ramdump` on a platform-selected SRAM range.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Residency counters and directory geometry | Priority channels and firmware logs | Tag selection and SRAM bounds |

Tests use a mailbox-backed firmware peer with configurable IDs,
queue lengths and handlers. They cover backpressure, all 63 tags,
out-of-order and delayed responses, firmware exports, bad offsets,
coalescing, mask ownership and removal at 125 register accesses. See
`tests/log.rs` for producer overrun, short reads, unaligned messages and
timestamp conversion.
Kani checks wrap, sequence selection, aperture bounds, counter assembly,
slot limits, residency accounting, ring distance and log fields. The WASI
example exchanges a priority mask with a loopback service. Firmware
execution, trace storage and hardware clocks are external.

[Control futures](tests/transport.rs) are `Send` with `NopHal` and a
`Sync` snapshot of the firmware directory. On x86-64 in a debug build,
`Controller::flush` takes 240 bytes and `Channel::request` with four
words takes 296 bytes.

# halos-dp-aux

Native DisplayPort AUX bus access. The shared `dp::aux` codec validates
each command. `Window::linear` increments a DPCD address in up to 16-byte
transactions. `Window::fifo` repeats an address with a caller-selected
width. Both validate the complete range before the first command. The
Linux references are `drivers/gpu/drm/display/drm_dp_helper.c` and
`hdcp/samsung/auth13.c` for FIFO reads.

## Ownership and recovery

A running source implements `Aux::transfer` for a single checked message.
It owns its retries, bounded hardware waits and any cleanup after a
cancelled request. Lend the source exclusively for a complete read or
write. Serialize native traffic with I²C-over-AUX and hotplug handling.

A failed transfer reports the adapter's own error and the count of
bytes in preceding completed commands. The failed command may also have
changed the receiver, including a FIFO cursor. Reconcile with the target
protocol before replay. After cancellation no prefix length is known.
Use the source's I²C adapter for EDID.

`halos-dp-aux-model` provides sparse DPCD memory, interchangeable receiver
behavior, a command trace without payloads, per-command latency and
failure injection before or after delivery.

## Verification

| Tier | Evidence |
|---|---|
| T0 | no_std, unsafe forbidden, bare metal, wasm32, docs and clippy |
| T1 | Command validation, two properties over address spans and payloads |
| T2 | Repeated FIFO, cancellation, ambiguous writes and removal at all 33 commands of a 522-byte read |
| T3 | Two Kani harnesses prove linear and FIFO chunk extents |

Nine integration tests. The `dp_aux_wasm_demo` Wasmtime example writes
and reads a DPCD range then loses one write completion. A debug build
of `Window::read` with the memory model and `NopHal` occupies 368 bytes.
Criterion benchmarks build, with no timings recorded.

## Limits

The adapter must complete each entire message or return an error.
The caller owns policy for downstream branch routing, power management,
clock recovery and I²C-over-AUX transactions. No physical sink or
capture has been used.

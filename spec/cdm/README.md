# halos-cdm

Instruction encoding and bounded decoding for the Qualcomm camera command
dispatcher, shared by the dispatcher and its camera clients.

## Scope and Linux files covered

Opcode numbers and instruction layouts follow `cam_cdm_util.h` and
`cam_cdm_util.c`. The FIFO-indexed variant of `GEN_IRQ` follows
`cam_hw_cdm_submit_gen_irq` in `cam_cdm_hw_core.c`. `ope_core.c` supplies
examples of indirect, DMI and composite-event command lists.

## Layout and ownership

`command` checks counts, fields, register ranges and DMA spans.
`stream` borrows slices for zero-copy parsing and writes complete commands
into caller storage. The crate owns no mappings, memory or device state.

## Integrating

Use `Builder::push` to append an instruction or `Builder::extend` to
preflight a list atomically. Register offsets and the camera-relative
base must be aligned byte values in the 24-bit aperture. `Span::new`
takes a DMA byte address and byte count. Both indirect and DMI spans
encode the inclusive last-byte offset. Linux's `cdm_write_dmi` takes an
already encoded field. `Span::field` returns that value.

Pass host-order dwords to a dispatcher that emits little-endian DMA
words. `Decoder` returns each instruction and tracks the first unread
dword on error. `validate` requires a nonempty, complete list.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Command fields and streams | T3 | Six scenarios and four properties cover vectors, canonical round trips, capacity failures, invalid offsets, lengths and truncations |
| Bounds and output | T3 | Five Kani harnesses check the DMA aperture, FIFO byte updates, consecutive writes, unchanged short output and decoding of up to three arbitrary dwords |

The Criterion target compiles random-register encode and validation cases.
No timings are available. MMIO, control futures and a device model belong
to the dispatcher driver.

## Known gaps

The parser does not dereference DMA addresses or check authorization.
The submitter is responsible for mapping and synchronizing external data,
restricting register targets and validating the contents of referenced
buffers. This crate covers hardware instructions through opcode 14.
Private software-dispatch operations are rejected.

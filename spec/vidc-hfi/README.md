# halos-vidc-hfi

Qualcomm VIDC OX Host Firmware Interface. This allocation-free packet
codec handles the encoder and decoder ABI used by Venus AR50 Lite, and the
second generation spoken by the Iris cores (`gen2`).

## Scope and Linux references

The wire layouts and property identifiers follow Linux Qualcomm
`techpack/video/msm/vidc/vidc_hfi.h` and `vidc_hfi_helper.h`.
Command sizes, per-domain frame order and reserved words follow
`hfi_packetization.c`. Reply and sequence-change formats follow
`hfi_response_handler.c`, including the two supported FBD lengths
for each domain. Queue wrap and a one-word empty slot follow
`hfi_common.c` in `__read_queue` and `__write_queue`. The metadata codec follows
`vidc_hfi.h` and the accompanying UAPI `msm_vidc_utils.h`.

The second generation follows `hfi_command.h`, `hfi_property.h` and
`hfi_packet.c` of the `video-driver` module, with the reply rules of
`venus_hfi_response.c`.

## Layout and ownership

- `ids`, `status` and `property` expose wire discriminants.
- `command` emits a complete packet into caller scratch. An invalid
  command or a short destination leaves the destination unchanged.
- `message` and `sequence` read a packet without copying its variable
  fields. Unknown error codes remain observable. Unknown sequence
  property IDs are rejected because the stream has no inline lengths.
- `extra` handles length-prefixed metadata including record padding
  and the terminator. Typed payloads include indexed crop, MISR,
  pan-scan, aspect, slices, timing, QP, user data, stereo, color,
  HDR, both ROI layouts, CVP and VPx information.
- `ring` checks producer and consumer offsets, capacity and published
  lengths, then returns up to two copies and the next dword position.
- `queue` keeps the shared table of three queues and moves whole entries
  in and out of them, with the syncs, fences and index order. The codec
  and the computer vision engine use the same table. It touches no
  register and tells the driver when a doorbell is due.
- `gen2` holds the second generation, a separate packet form for the
  Iris cores. `Writer` builds a message of several packets, `Message`
  checks every packet size before it yields one, and `Sequence` collects
  the stream properties of a settings change. It shares only `ring` and
  the length rules with the older packets, since the queues are equal.

## Integrating

Read and write numeric words in little-endian order. The first word
is a byte length. Each command occupies at most 1 KiB, and receivers
accept packets up to 12 KiB. Use `Ring::push` or `Ring::pop` to plan
a transfer, complete both copies, then publish the new index with DMA
ordering. `Packet::parse` and `Message::parse` require exactly one
packet. Check the session ID, completion status and all buffer ranges
against live leases before returning ownership. The optional metadata
plane is a byte stream separate from the frame payload. Use `extra::records` to iterate the area
and `Record::content` to decode payloads. Use `content_with_roi` when
the encoder expects signed QP bounds in the map header. The record
type alone does not select between the two layouts. `Content::write`
clears alignment padding and writes one record per call, including
a final `Content::End` when requested.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Commands | T3 | Literal OX packets for lifecycle, properties, resources, registrations, compressed and uncompressed inputs and destinations |
| Replies | T3 | Status, diagnostics, image version, notifications, UBWC statistics, reference return and malformed packets |
| Ring and metadata | T3 | Split copies, empty-slot rule, short records, padding and generated round trips |
| Queues | T3 | Literal table, damaged headers, batches, oversized entries and generated traffic over the wrap against a separate firmware side |
| Second generation | T3 | Literal messages, every payload form, malformed sizes and counts, generated sequences and arbitrary words |
| Invariants | T3 | Fourteen Kani harnesses for lengths, indices, wrap, address bounds, metadata, decoder submissions, the firmware's consumer index and second-generation messages |

Thirty-nine tests include nine generated properties. The Criterion target
covers frame commands, completions and ring wrap. No measurements were run.

## Known gaps

This crate has no MMIO, firmware image or scheduler. Session property
values are caller-supplied words. Debug strings and vendor metadata extensions remain
opaque. With variable metadata the caller checks stream-specific
dimensions such as ROI map coverage. The codec covers the OX packet revision, single-allocation
frame planes and the sequence properties handled by the referenced Linux
driver. Other revisions, recovery-test commands and arbitrary multi-view
layouts need separate handling. Wire validation alone cannot establish
ownership, permissions or firmware compatibility.
The second generation lists the numbers the `qcom-iris` driver uses, not
every property of the vendor header.

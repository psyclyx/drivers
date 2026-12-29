# halos-mipi

MIPI packet integrity arithmetic shared by CSI-2 and DSI. This crate
owns no registers, lane state, clocks or DMA buffers.

## Scope and integration

- Use `ecc24` for [DSI](https://www.mipi.org/specifications/dsi)
  headers. It ignores the upper byte of a received FIFO word. Its
  low-bit masks agree with Linux `sun6i_dsi_ecc_compute`.
- Use `ecc26` for [CSI-2](https://www.mipi.org/specifications/csi-2)
  over D-PHY. The two extension bits occupy positions 31 and 30.
  `repair26` returns the corrected word and any single damaged bit,
  or the syndrome when two damaged bits are detected.
- Use `crc` on whole payloads, or extend `Crc::INITIAL` with fragments
  in wire order. Reset for each packet. C-PHY also protects each
  copy of the header with the checksum. `Crc` seeds the shared
  `hw::crc16` accumulator with all ones and emits the low byte first.

The code constructs the six parity masks and syndrome lookup by
enumerating odd-weight binary vectors at compile time. See CSI-2 v3.0
section 9 and the MIPI Alliance overview of
[packet headers and virtual channels](https://www.mipi.org/hubfs/Webinars/MIPI-Webinar-CSI-Mobile-Beyond-Imaging-Interface-Development.pdf#page=29).

## Verification

T3. Five tests cover all single and double bit positions, parity
against the Linux masks, the standard CRC check string, arbitrary
payload splits and generated headers. Four Kani harnesses check the
serial CRC recurrence, DSI parity independence, single-error correction
and double-error detection. The Criterion target exercises header
repair and a 2400-byte row checksum. No benchmark timings are claimed.

## Known gaps

These operations work at packet boundaries. Link training, header
replication, sequence checks and host error policy belong to the caller.
Distance guarantees apply through two errors in a protected header.

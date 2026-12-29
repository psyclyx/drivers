# Samsung CPIF formats

`halos-cpif` describes the shared-memory wire formats used by Samsung
modem interface drivers. It depends on `hw` for `ByteSource`, typed
fields and flag sets. All storage is caller-owned.

## Link layer

Use `Protocol::classify` to route an IPC channel. Select the extended
PDP range when negotiated. `Layout` selects SIT or SIPC5 and how to
pad frames in one direction. SIT has no alignment bit. Choose its
receive and transmit alignment independently. SIPC5 preserves the
per-frame padding bit and supports 16-bit, 32-bit and fragmented
length formats.

`Plan::ipc` applies Linux's 2048-byte SIT fragmentation limit.
`Plan::new` accepts an explicit maximum including the header, or zero
for a single frame. Check `wire_len` before reserving a queue, then
emit the individual frames or the entire message. Commit `after` as
the next sequence state only after publication. SIT counts down the
remaining fragments and repeats START on intermediate fragments in
the Linux transmit path. `Assembler` accepts that form and peers that
clear START after the first fragment. Keep one slot per interleaved
channel and packet identity. An error preserves any prior fragments.
The last completed message remains visible through `completed` until
the next successful push or explicit reset.

`Header::parse` needs just the wire header. Validate its `wire_len`
against the queue before copying. `Frame::prefix` splits one padded
frame from a contiguous sequence. `Interrupt` handles the low-byte
command and data masks in the IRQ mailbox.

## Packet processor

`pktproc` encodes the shared queue records, v2 receive and uplink
configuration words, ring and socket receive descriptors, AP buffer
offers and uplink descriptors. The 36-bit base representation requires
16-byte alignment. Descriptor addresses are always byte addresses.
`Status::checksum_ok` follows the two hardware checksum flags and all
three error or ignore bits. `End::mark` handles the CP quota and the
last packet of a batch.

The codecs do not transfer ownership. The driver must check cursors,
channel policy, slot bounds, lengths and descriptor ownership before
accessing peer data. Apply DMA synchronization and fences at the
publication and observation points.

## References and verification

Linux sources under `radio/samsung/s5400` include
`include/{exynos_ipc,sipc5}.h`, `modem_io_device.c`,
`ipc_io_device.c`, `link_device_memory.h` and `link_{rx,tx}_pktproc`.
Channel numbers follow `dt-bindings/soc/google/exynos-cpif.h`.

17 tests include four properties over frame and descriptor round
trips and malformed prefixes. Six Kani harnesses check mailbox bits,
SIT fragmentation, header bounds, queue addresses and uplink sizes.
There is no hardware, policy, firmware or allocation in this crate.

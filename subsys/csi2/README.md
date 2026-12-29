# halos-csi2

Shared, allocation-free CSI-2 link, packet and image handling for sensor
and receiver drivers. The same lane map, virtual channel and row shape
can pass through an entire camera pipeline.

## Scope and references

- Ordered D-PHY data pairs and C-PHY trios. Data types follow Linux
  `include/media/mipi-csi2.h`.
- D-PHY HS-SETTLE timing from `drivers/phy/phy-core-mipi-dphy.c`,
  with inward rounding to whole picoseconds. Link rates use bits/s
  per pair or symbols/s per trio with 16 bits per seven C-PHY symbols.
- [CSI-2](https://www.mipi.org/specifications/csi-2) v3.0 section 9
  packets. See the MIPI Alliance
  [packet and VCX diagrams](https://www.mipi.org/hubfs/Webinars/MIPI-Webinar-CSI-Mobile-Beyond-Imaging-Interface-Development.pdf#page=29).
  D-PHY uses two VCX bits plus six ECC bits. C-PHY uses three VCX bits,
  checksums on the replicated header words, and filler at the end of
  long packets. Both protocols use the shared `mipi` integrity codec.
- Exact row and word counts for RAW6 through RAW28. Wire conversion for
  RAW6 through RAW24 follows CSI-2 v3.0 section 11.4. CPU conversion for
  RAW8 through RAW16 follows Linux V4L2 packed Bayer formats. Bayer phase
  tracks odd crop offsets.

## Layout and ownership

`link` and `packet` describe the sensor and receiver configuration.
`raw` processes borrowed rows. `wire` handles the low-level packet
header, data, footer and padding. `frame` encodes primary-image frames
and checks incoming packet sequences, including multiplexed channels.
`frame::Multiplex` budgets and emits several packed streams on the same
lane group with shared frame markers for each virtual channel.
The caller owns the packet storage and supplies one `Tracker` per
selected stream. There is no hardware access or mutable shared state.

## Integrating

1. Pass a physical order such as `&[1, 0]` to `Lanes::new`. Build a `Link`
   from a known line rate or use `Lanes::required` with the total demand
   including overhead. Use `PacketId::new` for channels 0 to 15 over
   D-PHY or 0 to 31 over C-PHY. Verify hardware limits independently.
2. Use `Raw::word_count` for a single long packet per row. `pack_wire`
   and `unpack_wire` operate on 16-bit sample slices. RAW16 transmits
   its high byte first. The CPU routines `pack` and `unpack` preserve
   the Linux little-endian RAW16 memory convention. RAW20 and RAW24
   use `pack_wide` and `unpack_wide` over 32-bit samples.
3. `wire::Packet::write` builds a long packet. `wire::Header::seal`
   adds a header and trailer around data already in place. Short packets
   need only `wire::Header::write`. `frame::Layout` computes complete
   image sizes, including optional line markers and C-PHY replication.
   Its `write` method emits all rows and markers.
4. `wire::Packet::read` corrects one-bit D-PHY errors and checks payloads.
   For C-PHY at least one header copy must pass. Conflicting good copies
   fail. `inspect` exposes bad payload checksums for hardware diagnostics.
   Discard a damaged physical burst if the header cannot be recovered.
5. `frame::Frame::read` verifies the selected virtual channel and data
   type, including marker pairing and equal-sized rows. Use `inspect`
   to retain damaged payloads with a count and first bad checksum.
   `rows` yields borrowed data. `copy` strips headers and side channels.
   For streaming input, feed decoded packets to a `Tracker`. A malformed
   boundary aborts the frame. Use `reset` after transport loss.

### Simultaneous image streams

Use `Multiplex::new([image, short, metadata])` with one `Layout` per
stream. Channels can use different row counts or packet sizes.
Two streams on the same channel must have different data types.
Only one stream per channel can generate line markers. Every virtual
channel receives one FS and FE pair. `encoded_bytes` accounts for those
markers, header replicas, CRCs and padding. Pass the frame clock and
total clocks per period to `payload_rate` for the aggregate bit demand.

`write` takes an array of packed payloads. It emits simultaneous rows in
layout order and distributes shorter streams proportionally over the
frame. To choose an explicit packet order, use `start`, then `row` for
each payload and `finish`. Channel tracking remains independent.
`Report::user_width` accepts a caller-confirmed raw precision only for
the user-defined 0x30 to 0x37 range.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Formats and links | T3 | Six scenarios and three properties for rates, lane order, data types, byte order and failures |
| Packets and rows | T3 | Six scenarios and three properties for wire packing, extended channels, header damage, filler, maximum word count and truncation |
| Frame sequences | T3 | Five scenarios and two properties for multiplexing, markers, CRC diagnostics, size arithmetic and payload recovery |
| Concurrent output | T3 | Three scenarios and one property for shared markers, explicit row order, aggregate rates and preservation of all streams |
| Invariants | T3 | Thirteen Kani harnesses for lane uniqueness, identifiers, row sizes, Bayer phase, RAW7 and RAW10, wide samples, stripe alignment, D-PHY and C-PHY headers, frame release, shared marker accounting and row scheduling |

The `csi2_wasm_demo` example repairs a header and decodes a RAW10
frame. The Criterion target covers row conversion and C-PHY packet
validation. No benchmark timings are claimed.

## Known gaps

PHY symbol coding, synchronization, lane deskew, embedded clocks and
link training are external. Packet buffers exclude PHY sync words.
The frame helpers expect uniform uncompressed rows with one primary
packet per line. Incomplete rows, compressed data and very large lines
can use the packet interface directly. No conversion is supplied for
RAW28. Hardware padding, byte swaps and DMA stride remain caller policy.

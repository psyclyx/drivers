# halos-jpeg

Allocation-free baseline JPEG marker and entropy codecs. Geometry, table
selection and restart placement can be shared by a hardware decoder,
a software device model and a stream inspector.

## Scope and references

[ITU-T T.81](https://www.itu.int/rec/T-REC-T.81-199209-I/en)
([public document](https://www.w3.org/Graphics/JPEG/itu-t81.pdf))
specifies block order, frame, scan, table and restart syntax in Annexes
A and B, canonical codes in C, baseline coding in F and example tables
in K. The example data and IJG-style percentage scaling also appear
in Linux `exynos/smfc/smfc-regs.c`. The marker subset supports streams
consumed by `exynos/smfc/smfc-stream-parser.c`.

The codec handles one 8-bit sequential Huffman scan with gray, 4:4:4,
4:2:2, vertical 4:2:2, 4:2:0 or 4:1:1 sampling. Component labels are
distinct and scan order must match frame order. Quantizers and Huffman
tables may be sparse or optimized. The decoder checks prefix capacity,
symbol validity, byte stuffing, padding, coefficient ranges, restart
positions and EOI.

## Layout and ownership

`frame` owns geometry and padded MCU traversal. `tables` resolves the
active slots. `markers` parses a stable `hw::ByteSource` or emits a
compact header. `scan` consumes or produces one 8×8 block per callback.
Quantizers and quantized coefficients both use zigzag order. `ZIGZAG`
maps these indices to row-major order.

## Integrating

Supply a fresh or reusable `Tables` store to `parse`. Discard its contents
after any parse error. Check dimensions and work limits before allocating
or decoding. `Header::sos` locates the SOS marker and `Header::entropy`
points beyond that segment. `check_scan` checks framing without interpreting
symbols. `decode` validates the full scan. Both return the offset beyond
EOI so a caller may locate another appended image. Discard partial blocks
if decoding fails.

For compression, use `Tables::quality` or provide tables directly.
`Frame::header_len` plus `Frame::scan_bound` is a conservative byte
capacity. `write_header` checks the whole header before emission. A
failed `encode` can leave partial output in the supplied slice.

## Verification

| Component | Tier | Evidence |
| --- | --- | --- |
| Tables and geometry | T3 | Quality and size properties, example tables, sparse selectors, prefix and alphabet failures |
| Markers and scans | T3 | Truncation at every byte, mutated streams, stuffing, restart rollover, long runs, signed coefficient round trips |
| Arithmetic | T3 | Six Kani harnesses for MCU and restart bounds, category inversion, DC differences, quantization and Huffman tree capacity |

The 13 native tests include four properties. An external interchange
check used libjpeg-turbo 3.2.0 to compress a 93×65 RGB image at quality
89 with all six sampling arrangements, standard and optimized tables,
and restart intervals zero and five. Decoding and re-encoding the
coefficients preserved all 24 entropy payloads byte for byte. `djpeg`
also produced identical pixels before and after each round trip.

The Criterion target compiles marker parsing and block coding cases.
No benchmark numbers are available. This specification crate has no
device access or asynchronous control operations.

## Known gaps

Progressive and arithmetic JPEG, abbreviated streams, multiple scans,
DNL, lossless JPEG and component reordering are outside the supported
subset. APPn and COM payloads are skipped. Color interpretation, DCT,
edge extension, scaling and pixel layout belong to the consumer.

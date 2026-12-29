# halos-nvmem

Byte provider traits for direct and serial NVMEM. Scalar cells support
up to 64 little-endian bits, including fields that cross byte and bus
transaction boundaries. Larger regions use `Reader::read_at` and
`Writer::write_at`. The provider retains its access and range rules.

Use `Pair::new` to join two disjoint `Span`s, for example a pack
EEPROM and a gauge scratchpad. Each `Port` borrows a physical provider
and selects its bus from the host context. Identity selectors share
one bus. A transaction cannot straddle providers. The owner reserves
both physical ranges and serializes access across each sequence.

Use `Cell::write` only with exclusive access. It checks width before
any I/O and reads partial cells to preserve unrelated bits. Writes
spanning multiple commands can partially complete. The caller must
recover a failed transport and resolve any pending write cycle before
using the affected storage again.

T1 checks arbitrary reads and writes against bit-at-a-time references.
T2 covers QFPROM reads and SDAM, AT24 and MAX77779 scratch reads
and writes. Shared and split provider tests cover ordering, removal
and rejection of crossing writes before I/O. T3 checks range, extraction, replacement preservation and span translation.

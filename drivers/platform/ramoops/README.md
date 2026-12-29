# halos-ramoops

## Scope and Linux files

Persistent RAM on a little-endian system. The zone format and cursor
rules follow [ram_core.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/fs/pstore/ram_core.c).
The layout, trace version and crash timestamp follow
[ram.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/fs/pstore/ram.c). Console and
[pmsg](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/fs/pstore/pmsg.c) are byte streams.
Trace zones keep raw records, including optional per-CPU placement.

## Integration

Supply a retained-memory mapping that supports aligned word and byte I/O.
The platform must reserve it across restarts and select the required
mapping attributes. Use `Layout::new` and `zone` for a partitioned region
or a checked `Config` for a single zone. Loan the whole mapping using
one controller per nonoverlapping zone. Serialize its writers and readers.

`start` checks the header without clearing it. Save the previous boot's
data with `read`, which starts at the oldest retained byte. Call `clear`
to initialize a new zone, discard a damaged record or begin a new stream.
An all-ones signature reads as removal. A known cold mapping can be
initialized explicitly and the new header is checked. A clear resets
the length and cursor, leaving the payload bytes in memory.

Use `append` for a byte stream. A long write keeps its newest suffix.
Use `dump` to replace one crash slot, keeping the timestamp and the start
of the payload. Call `Layout::next_dump` to rotate slots. `stamp` returns
the timestamp, compression flag and offset of the stored payload.
`stop` leaves all bytes intact. Check the result of each write before
advancing a producer or dropping the mapping.

## Verification

T1 property tests cover ring contents, chunked reads, timestamps and
partition checks. An independent run against compiled LineageOS routines
compared 131,072 writes on capacities 1 through 256, including a full
inherited end cursor, with 35,250,287 identical image and readback bytes.
65,536 crash prefixes matched the kernel formatter. T2 includes a warm
restart, competing updates, malformed headers and a 111-access removal
and ordering audit. Twelve tests and eight Kani harnesses cover mapping
and cursor arithmetic, disjoint logs, timestamp digits of any number and
whole headers.
No asynchronous operations. Criterion covers wrap calculations and
timestamp parsing. `ramoops_wasm_demo` recovers a console from a prior
model instance.

## Known gaps

The format assumes no Reed–Solomon parity and 32-bit aligned zone
headers. The host supplies compression, trace record interpretation,
access policy, cache persistence and the choice of which crashes to
retain. A multiword append interrupted by power loss can leave a torn
record. Neither the software model nor the signature proves persistence
across a hardware reset.

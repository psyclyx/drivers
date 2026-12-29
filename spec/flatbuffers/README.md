# halos-flatbuffers

Checked standard FlatBuffers tables and vectors for firmware protocols.
The format follows [FlatBuffers Internals](https://flatbuffers.dev/internals/)
and the [AOSP C++ implementation](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/external/flatbuffers/include/flatbuffers/flatbuffers.h).

## Use

- Read a complete packet with `Table::root` or supply a size prefix and
  optional file identifier through `Table::open`. The reader accepts
  signed displacements on either side of the object, including shared
  vtables. It validates each requested field against the vtable, declared
  object extent, alignment and packet length.
- Select schema slots and widths explicitly. Use `scalar` for a schema
  default and `get` for presence. Byte vectors, UTF-8 strings, tables,
  nested buffers and fixed-layout structures borrow the input. Vectors
  of scalars and table references are decoded lazily.
- Write child objects first in a caller-provided slice. Assemble each
  table in schema slot order. Keep offsets local to the current builder.
  `tables` stages a variable-length offset vector inside the output
  slice while building its children. `nested` builds an independent frame inside a byte vector without a
  second buffer. `finish` returns the used tail. `finish_into` moves it
  to the front for transports that require a prefix.
- The caller owns schema validation, required fields and recursion
  limits. Access verifies only the parts traversed. Preserve IEEE
  floating-point fields through integers of the same width. The writer
  produces local vtables and does not share repeated strings. Alignment
  is supported through eight bytes. FlexBuffers, reflection and 64-bit
  offsets are outside this crate.

## Verification

Eleven native tests cover C++ reference packets, negative displacements,
raw fields, nested heapless construction, malformed buffers and three
property tests. The Rust-encoded test message was also accepted by
the AOSP [generated message verifier](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/host/common/include/chre_host/generated/host_messages_generated.h).
Eight Kani harnesses cover offsets, scalar and vector bounds, omissions,
framing and capacity checks.

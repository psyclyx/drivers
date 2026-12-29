# halos-protobuf

Protocol Buffers [wire format](https://protobuf.dev/programming-guides/encoding/)
for firmware messages. `Message::parse` checks a whole field stream before
exposing borrowed values. `Decoder` allows incremental access and stops on
the first malformed field. Nested byte strings remain opaque until the
caller requests a submessage. Numeric iterators combine packed and
unpacked segments in wire order. The codec accepts nonminimal varints
within the 64-bit limit and emits minimal encodings.

`Writer` appends into caller memory. A failed field or nested write
leaves the committed prefix and cursor unchanged. The schema owner
selects required fields, resolves oneofs, handles extension fields,
bounds recursion, and decides between last-value and strict uniqueness
semantics. The [2 GiB limit](https://protobuf.dev/programming-guides/proto-limits/)
applies to messages and strings. Booleans must be zero or one.
Deprecated groups, reflection and schema compilation are outside scope.

Nine native and Miri tests include a synthetic proto2 message encoded
independently with protoc 36.2, mixed packing, signed fields, short
buffers, malformed lengths and properties over arbitrary input. Seven
Kani harnesses check integer bijections, field progress, field lengths,
boolean validity and rollback under insufficient capacity.

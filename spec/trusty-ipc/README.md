# halos-trusty-ipc

Little-endian Trusty IPC framing from `trusty/drivers/trusty/trusty-ipc.c`.
The [virtio transport](../../drivers/virtio/virtio/) owns the queues.
The codec accepts borrowed byte slices and holds no session state.

Build the header from the user byte count and number of memory objects.
The 16-bit length includes every trailing 24-byte object. On reception,
pass the complete used length to `Header::read`. Use `payload` for the
user data extent, then decode the objects. Reject an invalid header
before inspecting any memory handles.

`Control` covers online, offline, connection, disconnection and handle
release messages. The transport validates endpoint state, keeps its own
reference to each grant and arranges reclamation through
[Trusty](../../subsys/trusty/).

[T1 tests](tests/wire.rs) cover framing and control messages. [Four
T3 proofs](src/proofs.rs) check size bounds, header fields, object
encoding and control layout.

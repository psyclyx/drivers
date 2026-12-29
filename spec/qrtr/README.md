# halos-qrtr

Checked Qualcomm IPC router v1 and compact v2 framing, flow control,
service announcements and QMI instance packing. See
[the LineageOS OnePlus implementation](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/net/qrtr).

`Frame::parse` expects exactly one word-padded transport message.
`peek_size` reads the fixed header of a stream. `Command` checks the type
and required body words, including the checksum for processor removal.
The codec borrows optional v2 words and the unpadded data. The caller
decides which nodes and services to accept.

Tests cover independent vectors, truncated bodies and packet length
arithmetic. Kani checks alignment, compact header size and the mapping
between QMI version and instance fields.

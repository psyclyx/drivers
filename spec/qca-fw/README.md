# halos-qca-fw

Shared firmware wire formats for Atheros WLAN drivers. See Linux
`drivers/net/wireless/ath/ath10k/{core.c,htc.[ch],wmi-tlv.[ch]}` and
the corresponding ath11k and ath12k files. This spec crate takes borrowed
bytes, has no device handle and embeds no firmware or board data.

| Component | Contract | Verification |
| --- | --- | --- |
| `board` | Parse the NUL-terminated API-2 magic, walk aligned IEs and match aliases in file order. The caller supplies the driver-specific name and magic. | T3 for bounded IE walks, T1 for selection and construction |
| `htc` | Eight-byte CE message header, payload and trailer slices, credit reports, READY, CONNECT and SETUP. The reply codec reads the 8-byte common prefix. Drivers with an extension check its additional length. | T3 for header and frame boundaries, T1 for control messages and credit policies |
| `wmi` | Mask command IDs, walk TLV streams, write nested arrays with zero padding. Driver policy specifies minimum lengths for each firmware revision. | T3 for padding and bounded traversal, T1 for builders |

Eight native tests, including three property tests, also passed under Miri
with four cases per property. Five Kani harnesses cover all header values,
HTC frames through 16 bytes, every input length to the padding check, TLVs
through 12 bytes and board records through 20 bytes.
`scripts/check.sh -p qca-fw` checks those plus both freestanding targets
and rustdoc. There are no futures or benchmarks in this codec crate.

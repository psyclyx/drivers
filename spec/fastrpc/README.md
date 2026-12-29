# halos-fastrpc

FastRPC SMQ messages, argument tables, page extents and process service
calls for 64-bit hosts. Linux sources include
[the downstream ABI](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/adsprpc_shared.h),
[adsprpc](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/char/adsprpc.c) and
[mainline FastRPC](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/misc/fastrpc.c).

| Profile | Context | Shared metadata | Completion |
| --- | --- | --- | --- |
| Downstream | 10-bit slot, asynchronous job bit, 48-bit sequence | 40 bytes per argument plus releases, CRCs, poll word and 12 performance fields | Original or v2 reply, early response and poll word |
| Mainline | 8-bit slot and 48-bit sequence | Same prefix through poll word | Original response or optional polling |
| Modern | As downstream | As downstream | As downstream, plus process states and signals |

`Modern` is the `dsp-kernel` module of the SM8850. Process creation takes
four arguments and images up to 5 MiB, protected heaps are gone, and
`Incoming` also decodes process states and the 8-byte signals.

`Scalars` encodes method, attribute and four argument counts.
`Invocation` and `Reply` operate on complete RPMsg packets. Use
`Context::new` and bind the same channel, host identity and protection
domain throughout a call. Match the full sequence before dispatch.
Version two scheduling and early indications can arrive before completion.

`Layout` computes byte offsets for the three argument tables.
`Page` checks aligned nonempty ranges and representable exclusive ends.
`Space::Bank` requires the complete IOVA extent to fit below 4 GiB.
`Space::Wide` has the bank from bit 56 up, for `qcom,dsp-iova-format`.
`Descriptor` represents the physical record, page list and argument
union. Keep private copies of all lengths and extents. Never dereference a
peer-controlled alias. The 4 KiB page and 128-byte inline alignment
describe the supported wire profile.

`service::Call` prepares process creation, attachment, release, page and
descriptor mappings, CPU information and capability queries. It validates
wire fields and computes input order, output size and sender identity.
The host authorizes process flags, binds memory and supplies name and
image bytes. The codec operates entirely on integers and byte slices.
It performs no assignments, allocation or I/O.

18 native and Miri tests cover exact messages, truncated inputs, page
boundaries, untrusted replies, metadata offsets and service payloads.
Eight Kani harnesses cover scalar packing, argument bounds, context
identity, stale responses, page containment and bank tagging. These
checks use synthetic inputs without a running remote DSP.

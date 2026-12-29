# halos-qcom-ipcc

IPCC protocol family shared by Qualcomm GLINK, QMP and SMP2P clients.
The caller selects a protocol window and provides client and signal IDs.
The driver owns the receive mode and requested masks, provides a bounded
single-ID acknowledgment API and publishes outgoing doorbells. A read of
all ones in RECV_ID is normal at idle. CONFIG distinguishes removal.

Based on `drivers/soc/qcom/qcom_ipcc.c` and
`include/dt-bindings/soc/qcom,ipcc.h` at LineageOS SM4350 revision
`98a38783f42f5588bf00cd933e299aedc589bc10` and Linux
[`drivers/mailbox/qcom-ipcc.c`](https://github.com/torvalds/linux/blob/master/drivers/mailbox/qcom-ipcc.c)
for explicit acknowledgment mode.

The SM8850 has the same registers, for the `mproc` and the `compute`
protocol. The `canoe` module names their clients, from
`include/dt-bindings/mailbox/qcom-ipcc-canoe.h` in the OnePlus SM8850 kernel.
This use is model-only.

## Verification and limits

| [T1 properties](tests/protocol.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Route encoding and mask replay | Doorbells and interrupt dispatch | Signal IDs and route bits |

The model exercises masking, echo, coalescing, removal and context loss.
Tests audit DMA publication, check IRQ and sender handle traits and sweep
removal across register accesses. Proptests cover route encoding and mask
replay. Kani covers packed IDs and valid bit indices. A WASI ping demo and
a Criterion notification target are included. All methods are synchronous,
with no future sizes or benchmark timings to report.

The sender has no completion register. Higher layers must handle a lost
notification or unresponsive peer. The caller supplies clock and suspend
policy and excludes stale handles after reset. The model has yet to be
compared with hardware.

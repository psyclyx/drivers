# halos-qcom-smem

Qualcomm SMEM v11 and v12 with a dedicated TCSR or SFPB hardware mutex.
Discovers the partition table, looks up cached and uncached peer data,
and allocates uncached global and per-host items. The v11 global heap
uses the fixed 512-entry allocation table. V12 uses the bootloader's
global partition and optionally the SIII item count.

## Integration

Map the single hardware mutex register selected for SMEM. Pass a coherent
SMEM mapping to `Controller::new` and run `start`. `Target::Remote`
uses Linux's global fallback. Use `Private` if an isolated partition is
required. `ensure` accepts a correctly sized existing allocation and leaves
its contents intact. `get` returns `None` for missing items. Item descriptors
can be used to request a short-lived `view` of a payload. This uses `hw::dma::View`
for item-relative access and cache maintenance.

The caller serializes all local lock users. The hardware mutex protects
metadata, while clients are responsible for payload ownership, barriers
and cache maintenance. No lock is held across an await. Stop clients
before resetting SMEM and rediscover their items after restart.

A processor that crashes while it holds the mutex keeps it. After its
shutdown, `bust` with its host number takes the mutex away from it and from
nobody else. Up to 30 hosts have partitions, as on the SM8850, where the
SoCCP is number 19 and the DCP number 22. That use is model-only.

## Linux references

LineageOS OnePlus SM4350 revision
`98a38783f42f5588bf00cd933e299aedc589bc10`.

- `drivers/soc/qcom/smem.c` for SBL versions, partition discovery,
  global and private allocation, item lookup and free space.
- `drivers/hwspinlock/qcom_hwspinlock.c` for the TCSR owner protocol.
- `qcom_smem_bust_hwspin_lock_by_host` and `SMEM_HOST_COUNT` in `smem.c` of
  the OnePlus SM8850 kernel.

## Verification

[T1 properties](tests/controller.rs) cover allocation and padding.
[T2 model tests](tests/) cover hardware mutex and partition access.
[T3 Kani proofs](src/proofs.rs) cover entry advancement and aligned size.

| Component | Evidence |
| --- | --- |
| TCSR | Arbitration races, loss of ownership, deadlines, register and DMA audit, removal at each access |
| Firmware | Independent v11/v12 layouts, reverse-growing cache lines, padding, malformed offsets, duplicate peers and corrupt canaries |
| Allocation | Peer unpacking, property tests on sizes and padding, Kani proofs for padded size and next-entry bounds |

Debug x86-64 sendability tests measure `start` at 328 bytes, `allocate`
at 448 and `get` at 352. The Criterion target looks up the last of 16
items under an uncontended hardware lock. No timings are available.
A WASI demo covers private item allocation and peer observation.

## Limits

Only the primary SMEM mapping is used. V11 records that point to a
different physical region return `Unsupported::Auxiliary`. New cached
allocations are firmware-owned. Tests simulate arbitration and use
synthetic layouts. Hardware and real bootloader contents remain untested.

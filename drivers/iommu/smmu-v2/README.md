# halos-smmu-v2

## Scope

[Arm SMMUv2](https://support.arm.com/documentation/ihi0062/dc)
AArch64 stage-1 DMA translation with 4 KiB tables, stream matching
and the Qualcomm v500 TBU or its successor, the QTB500. See the LineageOS
[Arm controller](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/iommu/arm-smmu.c)
and [Qualcomm backend](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/iommu/arm-smmu-qcom.c).
The QTB500 and the SM8850 settings follow `qtb500_*` and `qsmmuv500_*` in
`drivers/iommu/arm/arm-smmu/arm-smmu-qcom.c` of the OnePlus SM8850 kernel.
Shares the LPAE walker, table recycling, mapping preflight and TLB
request format with SMMUv3 in `iommu::arm`.

## Integration

Supply powered register views with native 64-bit MMIO and a mapped
length. `Config::cold` initializes a quiesced unit. `Config::v500`
preserves live firmware routes and restricts the tables to three
levels. Both fault unmatched streams. The platform can override
walk coherency, context attributes, ASID retention and timeouts.
Resolve the v500 auxiliary control register with `Policy::for_group`
before attaching the first master. Supply the group's stream keys and
the platform's `Actlr` ID, mask and value entries. The same value must
apply to every matching stream. A wildcard can intersect several rules.
Conflicting requirements fail before any context or route is changed.

Select a free bank with `domain`, supply page-aligned buffers, then
attach one or more non-overlapping stream keys. The ASID is the
bank index plus one. Keep page tables alive through detach and all
invalidation completions. Release firmware mappings explicitly
after draining their masters. A release that retires a firmware bank
keeps the bank in the shutdown set until the global barrier succeeds.
A partial cold reset likewise retains every slot and bank for retry.

Serialize TCU accesses and mask the interrupt around the worker's
acknowledge and resume. Obtain context and global captures with
`IrqHandle::take_irq` and `IrqHandle::take_global`. Retire split handles
before routing changes and recreate them afterwards. Captures carry
an opaque routing identity so identical fault syndromes after rebinding
cannot release a new stalled transaction. The worker verifies the
original fault cause cleared before issuing `RESUME`. For a timeout
or a dropped bank programming future, quiesce DMA, call `stop` and
wait for success before reusing any memory.

### The application SMMU of the SM8850

It is a `qcom,qsmmu-v500` with coherent walks and nine QTB500s in place of
the older TBUs. This crate drives it as a revision: the control unit, banks
and streams are the same. `Config::canoe` also lifts the lock on the auxiliary
control registers. If the secure world keeps it, the start goes on and leaves
an ignored-result event, as Linux does. Take the `Actlr` entries from
`qcom,actlr` of the node.

`Unit::CANOE` lists the units with their stream IDs, address widths and
ports. `ecats_qtb` asks a unit to translate an address. It fences off the
masters behind it for that time, unless the node says `qcom,no-qtb-atos-halt`
(`Halt::Skip`). The PCIe unit must never be halted, so the call refuses it.
`Qtb::outstanding` tells which port still waits for an answer after a
TLB synchronization timed out.

### A bank the GPU switches

The Adreno command processor writes `TTBR0` and `CONTEXTIDR` of its bank
itself. `Config::holi_gpu` describes the private SMMUv2 of the Adreno
619 on SM4350, including the implementation defined registers that every
start writes. `Config::canoe_gpu` describes the MMU-500 of the Adreno 840 on
SM8850: coherent walks, one `ACTLR` and the cache lock below. Build one page table per process with
`DomainConfig { asid, ..controller.domain(0)? }`. The ASIDs 1 to the
number of banks each belong to a bank, so use its own, zero or larger
ones. `asid_bits` bounds them.

On an MMU-500 `ACR.CACHE_LOCK` makes `ACTLR` read-only. `Config::unlock` makes every
start clear it and read it back, as `qsmmuv500_cfg_probe` does. If the
secure firmware keeps the lock, the driver reports an ignored result and
continues with the `ACTLR` that is there, like Linux. Linux clears it once
at probe; here a restart after a power loss clears it again. `Config::canoe`
does the same for the application SMMU. No other configuration touches the
register, `Config::v500` included (see Known gaps).

`attach_external` routes a stream to exactly the bank asked for and
fails if the bank or the stream has another user. The secure aperture
only covers bank 0, and the GPU is stream 0. From then on the driver
writes the two registers only when the bank is attached again. A
switch must not change the table geometry.

An owner who does not trust the master to switch points the aperture at a
bank that no stream uses and calls `switch` itself while the master is
idle. `current` shows whether the master got at the bank all the same.

- **Unmap.** Pass the table's `Flush` or `arm::Request` to
  `controller.bank(0)?`, also through `iommu::inv::complete`. Return
  retired table pages after it succeeds. The walker sees the unmapped
  entry before the TLB is told, and the call ends after the
  synchronization. If it is cancelled or times out, the flush is still
  owed and can be repeated.
- **Fault.** An `Event` carries FSR, FAR, FSYNR0 and 1, CBFRSYNRA and
  the live TTBR0 and CONTEXTIDR. The GPU driver decodes the client in
  FSYNR1. If the fault did not stall, the tables may have been switched
  since. `set_faults` changes stalling, hits under a fault and the
  interrupt of the live bank, and returns what the hardware accepted.
- **Recovery.** Collect the event, call `terminate_stall`, then halt
  the GPU's bus. A stalled transaction would keep the halt from
  completing. The call works after a failed or cancelled command too.
- **The upper half.** The command processor enables the walks of both
  halves of the address space when it switches tables, although the driver
  had disabled the upper one. `External::upper` names an empty table for it,
  so that an address up there faults. Linux leaves `TTBR1` without a table.
- **Power.** `restart` declares all registers lost, starts the unit and
  attaches the bank with its first root. The tables in memory stay.
  Skip invalidations while the power is off, as the TLB starts empty.
  Set the aperture and attach other banks again afterwards.

For such a bank the driver insists on the register bits that select the
table and enable translation. Hints, attributes and implementation
defined registers may read back as anything. `start` and `stop` follow
the same rule for every unit: translation on, unmatched streams faulting,
entries invalid and banks off.

A device model can embed the `Model`. `transact` and `transfer`
translate as the bus master, `switch_table` changes the table base and
`outcome` tells what became of a stalled transaction. They need a
`sim::Bus` and no `Sim`. Cached entries outlive the tables until they
are invalidated, and `collapse` loses the registers.

### DMA in another simulator

The model's `dma_pages` builds a `sim::DmaPages` snapshot from
`iommu::lease::Mapping` records for an installed stream. It issues
ECATS and device translations for the endpoints of each 4 KiB page
and verifies both against the expected physical target. It checks
write denial on read-only pages. Write-only grants expose only writes
through the snapshot. The model supports unprivileged RAM here.

After activation, install the completed snapshot on the bus of the
device model. Stop DMA before clearing it and recapture after any
stream, table or permission change. The snapshot has no live link
to subsequent invalidations. An empty snapshot blocks device DMA.

## Verification

| [T1 properties](tests/device.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Stream matching and shared controls | Context ownership and translation faults | TLB invalidation and match overlap |

Sixty-four tests cover extended IDs, handoff, wildcard ACTLR selection,
retargeting and sharing,
empty-root publication before initial mapping, translation caching, VA and bank invalidations, standard ATS,
faults, TBU ownership, recovery, cancellation and snapshot permissions. The audit repeats
the translation and fault path with removal at 154 MMIO boundaries, and the QTB500 path at 128.
The external bank has its own audit and a removal sweep over 304
boundaries through attach, fault recovery and restart. It is cancelled
at every sleep, and a property test compares three switching tables
with an oracle. WASI runs a translated read through the same table bytes as the
hardware model, then faults after unmap. Nine Kani harnesses check wildcard
intersection, geometry, ACTLR agreement, VA operand packing,
invalidation plans, external roots, ASID ownership and QTB500 requests. Criterion covers those two
operations. On x86-64 with zero MMIO, Send futures measure 616 bytes
for start, 848 for attach, 776 for an external attach, 824 for restart,
504 for invalidate, 544 for ECATS, 576 for the same through a QTB500, 664 for detach and 488 for stop.

## Known gaps

This implementation covers stream matching and non-secure stage 1.
Stream indexing, stage 2, nested translation, AArch32 formats and
performance/debug buses are outside that path.
`Config::v500` leaves `ACR.CACHE_LOCK` alone, so the `ACTLR` of such a unit
only takes if firmware cleared the lock. The model caches
leaves and table pointers. It has no speculative hardware walker.
There is no TTBR1 half, so kernel buffers of a GPU have to be mapped in
every process table.

Handoff, route reclaim, attach, mapping and detach have run on an
SM4350 (Snapdragon 480) with its hypervisor in place, for its USB and
UFS controllers. The SM8850 settings and the QTB500 are
model-only. When a synchronization times out, Linux also reads three
registers through the secure monitor to name the unit, which is left to the
caller. External banks, TBUs, stalls, cold reset, and clock and
power sequencing still need validation on silicon.

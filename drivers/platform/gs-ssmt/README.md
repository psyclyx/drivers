# halos-gs-ssmt

Google Tensor SSMT virtual IDs and system cache overrides. Allocation-free
family code for accelerators, audio and video masters. There is no DMA,
sleep or IRQ handling in the SSMT itself.

## Scope

The full aperture has a read-only mode and seven banks of 128 dwords.
The identity view addresses only read and write VID. Its caller supplies
the mode. The cache view addresses read and write physical partition IDs,
AxCACHE and two allocation overrides. These view starts follow
`gxp-gsx01-ssmt.h`, `soc/google/s2mpu/ssmt.c` and `mfc_slc.c` in Linux.
Other relevant reference clients include `aoc_v1.c`, `bigo_slc.c` and
`gxp-gsx01-ssmt.c`.

Use `Controller<M, N>` for an exclusive MMIO view. Set `N` to the highest
owned stream plus one, up to 128. Config masks bound both the writable
indices and fixed ID values. Rules can target several streams. Distinct
fields at the same index can appear in separate rules. `Setting::Pass`
forwards the master's attribute where supported. Use that only with
trusted clients whose available attributes have been checked separately.
In client mode `context` maps an index to the same VID or to zero.

## Ownership

Supply clocks and isolate the master first. Install IOMMU and second-stage
mappings and acquire any system cache partitions before enabling traffic.
`start` snapshots affected words, checks every write and publishes a full
barrier. `patch` retains unmentioned overrides. `replace` restores omitted
fields and can replay a whole profile after register loss. Quiesce the
master before making changes. Wait for `stop` to restore the inherited
state before returning partition IDs or mapping ownership.

Keep traffic isolated on failure. A readback mismatch retains all saved
words for a retry of `stop`. A mode change requires the owner to restore
the prior hardware mode or take the block out of service. All-ones reads
signal removal. The embedding must then isolate the master externally.

## Verification

| Area | Tier | Evidence |
| --- | --- | --- |
| Selection | T3 | Five Kani harnesses cover prefixes, offsets, mask enforcement, non-overlap and field widths |
| Operation | T2 | Nine tests including three properties cover all views, rollback, disjoint ownership, mode changes, removal and maximum width |
| Register path | T2 | Ordering and sync audits plus removal across 163 accesses |

`Controller<ZeroMmio, 128>` is `Send` and under 4 KiB on x86-64. The
model decodes offsets independently, resolves incoming attributes and
can reject writes or change the reported mode. `gs_ssmt_wasm_demo`
demonstrates signal selection and restoration. The Criterion target
compiles a 128-stream profile check. No timing results are available.

## Known gaps

Only the non-secure windows above are supported. The caller supplies
stream numbering, mode for subwindows, trust policy and ID grants.
No data-path timing, IOMMU translation or physical cache effects are
simulated. Hardware behavior and accessibility remain unverified.

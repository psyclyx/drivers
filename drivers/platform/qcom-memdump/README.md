# halos-qcom-memdump

## Scope and Linux files

Register an authorized, contiguous set of firmware crash records through
Qualcomm IMEM. A second controller publishes an optional HLOS minidump
directory in SMEM. The host supplies every permitted allocation and
holds it through the registration.

| Component | Reference |
| --- | --- |
| IMEM handoff, V2 root and apps tables | [memory_dump_v2.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/memory_dump_v2.c), [memory_dump.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/soc/qcom/memory_dump.h) |
| CPU format-2 recipes | [update_reg_dump_table and config_cpuss_register](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/memory_dump_v2.c#L95) |
| SMEM item 602, ELF64 section and program headers | [msm_minidump.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/msm_minidump.c), [minidump_private.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/minidump_private.h) |
| Register trace buffer, event IDs and wrap timestamps | [msm_rtb.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/kernel/trace/msm_rtb.c) and [msm_rtb.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/include/linux/msm_rtb.h) |

## Layout and ownership

Use `wire::required` to size the coherent, physically contiguous
4 KiB-aligned reservation. It contains two full tables followed by a
64-byte descriptor and a payload for each entry. The 336-entry limit
applies to the number of entries. The client ID is a separate u32.
The driver requires valid word-sized records and names that fit.
The slot index distinguishes records with the same ID.

Map IMEM starting at the table pointer. The vendor routine also writes
an eight-byte length at offset 0x724 from that pointer. The platform
must authorize the enclosing range through `regs::WINDOW` and provide
a native 64-bit pointer access if another agent can sample either half.

## Integrating

1. Create the controller, then `prepare` once previous crash data has
   been consumed. That call clears the whole reservation. Initialize
   private records through `payload`. Optional `cpu::Plan` checks the
   per-CPU and system command and result sizes before writing. Use only
   host-approved register banks and commands.
2. Implement the idempotent bridge request. The [SCM integration
   test](tests/audit.rs) uses the QTEE shared-memory bridge with
   `Policy::HOST`. Resolve ambiguous monitor calls before confirming
   a lease change. `start` publishes the size and table after acquisition.
3. For minidumps, supply a view of the global SMEM directory, the host
   identity, encryption requirements and separate metadata storage.
   [The SMEM test](tests/smem.rs) obtains the item from a live allocator.
   Hold the client buffers and metadata through every publication.
   `mini::Controller::publish` validates additions, changes or removals
   as a complete replacement. It changes only the HLOS slot.
4. Synchronize with firmware, withdraw the minidump list and then call
   `stop` on the V2 controller. It clears the pointer before releasing
   the bridge. Retry an interrupted withdrawal. Use `after_reset` only
   when external reset has retired every peer and its pointers.

## SM8850

The dump table, the IMEM pointer (`0x14680010` there) and the SMEM
minidump did not change, so both controllers work as they are. The CPU
register record 0xef is still format 2. New are eight records from ID
0x1f0 with system registers per CPU, in format 1, which `cpu::special`
fills. Linux can release the groups below `qcom,dynamic-mem-dump` at
runtime. Here the host leaves the unwanted ones out of the list before
`prepare`.

### Minidump geometry

Linux uses a 12-byte client name field including the terminator. For
empty or overlong names, `Entry::slot` uses the KMDT0x identifier so
similar names remain distinct. Supply an explicit `Name` if the ID
does not fit or the result collides. The firmware array is followed
by an AArch64 ELF core header. Its four initial sections count against
the section table, avoiding overlap with program headers at capacity.
With 201 slots the usable limit is 197 client sections.

## Register trace buffer

Supply an uncached, physically contiguous allocation of up to 1 MiB to
`rtb::Trace`. Use one lane for the shared ring, or a power-of-two lane
count for disjoint per-CPU slots. Each lap starts with an unfiltered
timestamp anchor. The writer keeps a wrapping 32-bit index per lane.
Each 40-byte record ends with a scheduler timestamp and a cycle count.
The effective slot count rounds down to a power of two. The full extent,
including its zeroed tail, appears in the `KRTB_BUF` minidump entry.

Call `entry` to include it in the SMEM publication above. Serialize log
calls, keep timer and memory accesses outside tracing and select only
authorized event classes with `set_filter`. Freeze before capture and
retain the mapping until the directory is withdrawn and readers stop.

## Verification

| Tier | Coverage |
| --- | --- |
| T1 | Reservation sizing, generated ELF layout bounds, CPU recipe encoding, name and range checks |
| T2 | 23 tests including four provider interruption boundaries, failed writes, encryption policy, lease retention, replacement, and removal at 16 IMEM, 12 SCM and 10 SMEM accesses. Fence, sync and Miri checks passed |
| T3 | Eight Kani harnesses for payload bounds, reservation addresses, register bank ranges, recipe sizes, ELF offsets, fallback names, trace capacity and disjoint lanes |
| Reference | The C layout matched 4,579,328 bytes for 57 V2 records and 262,144 register commands. The compiled minidump routines matched 198 firmware and ELF64 layouts covering 19,503 client sections |
| Reference | Compiled C trace writers matched 128 MiB of snapshots across shared and eight-lane rings. Each processed 524,288 events and accepted 262,025 with changing filters. |

WASI exercises registration and a simulated result. On native x86-64
the start and stop futures are Send and measure 104 bytes each with an
immediate provider. Minidump publication is synchronous. The benchmark
builds without timing measurements.

## Known gaps

Firmware capture, access authorization, encryption, reset coordination,
power policy, architecture-specific panic notifiers and crash analysis
belong to the platform. V2 records share one reservation. Register new
V2 layouts while detached. The minidump writer supports the revision-1
little-endian ARM64 layout. No live hardware or physical crash was used.

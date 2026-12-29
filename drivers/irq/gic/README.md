# halos-gic

A pure, verified, `no_std` driver for the Arm Generic Interrupt Controller:
GICv3/v4 (distributor, redistributors, system-register CPU interface) and
GICv2 (memory-mapped distributor and CPU interface). It is the hardware
knowledge of Linux `drivers/irqchip/irq-gic-v3.c`, `irq-gic.c` and
`irq-gic-common.c` as plain data and synchronous register sequences, with
every effect behind a trait the caller implements. No allocation, no locks,
no atomics, no `unsafe`.

The GICv3 CPU interface is system registers (`ICC_*_EL1`). A crate that
forbids `unsafe` and builds for wasm cannot execute `mrs`/`msr`, so the
driver is generic over a `CpuIf` trait the caller implements: with inline
assembly on bare metal (`harness/scenarios/src/gic.rs`), with trap
handlers in a hypervisor, with the model's handle in tests
(`gic_model::ModelCpuIf`).

The crate builds for `wasm32-unknown-unknown` and `x86_64-unknown-none`;
the same code drives the GIC model under `wasmtime`
(`drivers/irq/gic/model/examples/gic_wasm_demo.rs`) and QEMU's GICv3 and
GICv2 on bare-metal aarch64 (`harness/boot-qemu`, scenario `gic_timer_irq`),
where the Arm generic timer's interrupt is really delivered.

## Scope

| Implemented | Where |
|-------------|-------|
| `GICD_*`, `GICR_*` (`RD_base` and the `SGI_base` banks), `ICC_*` and GICv2 `GICC_*`/`GIC_DIST_*` offsets and bit fields with Linux's names; the extended-SPI (`*nE`) banks | `regs.rs` |
| INTID ranges (`__get_intid_range`), the bank and index of an INTID (`convert_offset_index`, the EPPI-after-PPI rule), bit/two-bit/byte/`IROUTER` positions, `GICD_TYPER`/`GICR_TYPER` counts (`GIC_LINE_NR`, `GIC_ESPI_NR`, `GIC_ID_NR`, `GICR_TYPER_NR_PPIS`), the device-tree interrupt specifier (`gic_irq_domain_translate`) | `wire/intid.rs` |
| `gic_cpu_to_affinity` (with the ASR8601 shift), the `GICR_TYPER` affinity compare, `MPIDR_RS`, `gic_compute_target_list` as an iterator, `gic_send_sgi`'s `ICC_SGI1R_EL1` encoding and its decoding | `wire/affinity.rs` |
| `GICV3_PRIO_*`, `DEFAULT_PMR_VALUE`, the non-secure priority view, `gic_get_pribits`, `gic_has_group0`'s probe value, the `ICC_AP{0,1}R<n>` count, `gic_prio_init`'s decision as `Priorities` | `wire/prio.rs` |
| `gic_quirks[]` of both drivers as data (IIDR rows, compatible/property rows, the RK3399 machine check, the T241 SoC id), `gic_enable_quirks`/`gic_enable_of_quirks` as `quirks_for` | `quirks.rs` |
| Distributor: `gic_validate_dist_version`, `GICD_TYPER`/`TYPER2` with the HIP06/07 and Cavium 38539 fix-ups, `gic_dist_init` (+ `gic_dist_config` and the ESPI set-up), RWP waits, the RK3399 `GICD_CTLR.DS` workaround, enable/disable/`gic_mask_irq`, `gic_set_type` with the read-back check, priorities, `gic_set_affinity` (mask, `IROUTER`, unmask), pending/active state | `dist.rs` |
| Redistributor: `gic_iterate_rdists` + `__gic_populate_rdist` (stride, `VLPIS` frames, `Last`, single-redistributor regions), `gic_enable_redist` both ways (MSM8996 skips it), `gic_cpu_init`'s Group 1 and `gic_cpu_config`, per-SGI/PPI/EPPI operations, PPI misconfiguration as a warning | `rdist.rs` |
| CPU interface: `gic_enable_sre`, `gic_has_group0`, `gic_cpu_sys_reg_init` (PMR, `BPR1`, EOI mode, active priorities Group 0 first, `IGRPEN1`, RSS), acknowledge with `gic_complete_ack`, EOI in both modes, `gic_deactivate_unhandled`, the GIC-700 2941627 decision, `gic_ipi_send_mask` with its barrier, `gic_cpu_pm_notifier`'s Group 1 off | `cpuif.rs` |
| Classes of CPUs for shared (1-of-N) SPIs on GIC-600, GIC-700 and the Qualcomm virtual GIC, and `GICR_CTLR.DPG1NS` for a CPU that leaves. A revision of the distributor this crate drives, so it is here | `classes.rs` |
| GICv2: `gic_get_cpumask`, `gic_dist_init`, `gic_cpu_init`/`gic_cpu_if_up` (APR clear on an Arm GICv2, bypass bits kept, `EOImodeNS`), `gic_handle_irq`'s acknowledge with the SGI source kept for EOI, `gic_set_affinity` with EMEV2's `rmw_writeb`, `gic_ipi_send_mask` and the uniprocessor self-IPI, `gic_cpu_if_down` | `v2.rs` |

### Linux files covered

* `drivers/irqchip/irq-gic-v3.c`: `gic_prio_init`, `gic_get_pribits`, `gic_has_group0`, `__get_intid_range`, `gic_irq_in_rdist`, `gic_do_wait_for_rwp`, `gic_enable_redist`, `convert_offset_index`, `gic_peek_irq`, `gic_poke_irq`, `gic_mask_irq`, `gic_unmask_irq`, `gic_irq_set/get_irqchip_state`, `gic_irq_set_prio`, `gic_eoi_irq`, `gic_eoimode1_eoi_irq`, `gic_arm64_erratum_2941627_needed`, `gic_set_type`, `gic_cpu_to_affinity`, `gic_deactivate_unhandled`, `gic_complete_ack`, `gic_irqnr_is_special`, `__gic_handle_irq`, `gic_dist_init`, `gic_iterate_rdists`, `__gic_populate_rdist`, `gic_cpu_sys_reg_enable`, `gic_cpu_sys_reg_init`, `gic_cpu_init`, `gic_compute_target_list`, `gic_send_sgi`, `gic_ipi_send_mask`, `gic_set_affinity`, `gic_cpu_pm_notifier`, `gic_irq_domain_translate` (OF case), `gic_quirks[]` and the `gic_enable_quirk_*` hooks, `gic_init_bases` (order, `supports_deactivate_key`), `gic_validate_dist_version`.
* `drivers/irqchip/irq-gic.c`: `gic_poke_irq`/`gic_peek_irq`, `gic_mask/unmask_irq`, `gic_eoi_irq`, `gic_eoimode1_eoi_irq`, `gic_set_type`, `gic_handle_irq`, `gic_get_cpumask`, `gic_check_gicv2`, `gic_cpu_if_up`, `gic_dist_init`, `gic_cpu_init`, `gic_cpu_if_down`, `rmw_writeb`, `gic_set_affinity`, `gic_ipi_send_mask`, `gic_quirks[]`; `gic_irqs` from `gic_init_bases`.
* `drivers/irqchip/irq-gic-common.c`: `gic_enable_quirks`, `gic_enable_of_quirks`, `gic_configure_irq`, `gic_dist_config`, `gic_cpu_config`.
* `drivers/soc/qcom/gic_intr_routing.c` of the SM8850 kernel: `gic_quirks[]`, `gic_do_class_update_physical`, `gic_do_class_update_virtual`, the `DPG1NS` part of `trace_gic_v3_set_affinity`.
* `include/linux/irqchip/arm-gic-v3.h`, `arm-gic.h`, `arm-gic-common.h`, `arm-gic-v3-prio.h` for every name, bit and constant.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, lifecycle, kernel wiring
src/regs.rs       register maps and bit fields
src/wire/         intid.rs affinity.rs prio.rs: pure, usable alone
src/sysreg.rs     the CpuIf trait (ICC_*_EL1)
src/quirks.rs     Quirks (hw::flags!), GICV3_QUIRKS, GICV2_QUIRKS, Firmware, quirks_for
src/ctrl.rs       Config (for_iidr, for_regs, for_gicv2), Timeouts::LINUX, RwpPending
src/banks.rs      the per-interrupt bank operations GICD, GICR SGI_base and the GICv2 distributor share
src/dist.rs       Distributor<M: Mmio>
src/rdist.rs      find, Redistributor<M: Mmio>
src/classes.rs    Class: which CPUs take a shared SPI
src/cpuif.rs      CpuInterface<C: CpuIf>
src/v2.rs         v2::Distributor<M>, v2::CpuInterface<M>, v2::Ack
src/error.rs      hw::errors! vocabulary: Wait, Invalid, Unsupported (Error = hw::Error<Vocab>)
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            scenario tests against halos-gic-model through halos-sim
benches/          criterion data-path benchmark
```

Carved by who may touch what, not by `struct gic_chip_data`:

* `Distributor` is one per system and shared by every PE; its methods take
  `&self` and the caller serialises them (Linux uses the `irq_desc` lock).
* `Redistributor` and `CpuInterface` are one per PE, owned by code running
  on that PE. The CPU interface is the data path: `ack` is one
  `ICC_IAR1_EL1` read plus (EOI mode 1) one `ICC_EOIR1_EL1` write and an
  `isb`; `eoi` one write and an `isb`. No waiting, no logging.
* `Priorities` (the outcome of `gic_prio_init`) and `Config` are plain
  values the caller computes once and passes to each part.
* The GIC does no DMA without an ITS, so the only `Fence` is the
  `DmaWrite` (`dsb(ishst)`/`dmb(ishst)`) `send_sgi` issues before raising an
  SGI, ordering the sender's stores before the IPI.

Control-path waits are `GICD_CTLR.RWP`, `GICR_CTLR.RWP` and
`GICR_WAKER.ChildrenAsleep`, all labelled `hw::wait::bit` under
`Timeouts` (two `Bound`s, Linux: 1 s, polled every 1 µs). Linux logs and
carries on when they expire; here they return `Error::Timeout {
waiting_for, .. }` and report `Event::Waited` (so the crate no longer logs
"redistributor failed to wakeup"), and an all-ones read is `Error::Gone`.
Errors are `hw::Error` over an `errors!` vocabulary.

Masking is split for contexts that cannot wait: `Distributor::mask_nowait`
and `Redistributor::mask_nowait` (`&self`, no `hal`) clear the enable bit
and return an `RwpPending` token at once; `wait_rwp(hal, token)` is the
`async` half that waits for `RWP`; `mask` is both (`gic_mask_irq`). The
token is `#[must_use]` and may be dropped where the caller does not need
the confirmation. GICv2 has no `RWP`, so its `mask` is sync. `send_sgi`
asks only for a `Barrier`. The register maps are `hw::regs!`:
`gicd::GICD`, `gicr::GICR`, `gicc::GICC`, `gicv2::GICV2_DIST` (array rows
for every interrupt bank; every row `unordered` except GICv2's `SOFTINT`,
which publishes the sender's stores to the target CPU); the model takes
its single-register offsets and the interrupt-bank ranges (`regs::bank`) from them.

For CPU power-down, stop the CPU interface and disable all interrupt
groups before calling `sleep`. Both `sleep` and `wake` finish any pending
`GICR_WAKER` handshake before reversing `ProcessorSleep`. A cancelled sleep
can therefore be followed by `wake` on failed entry. Resume the CPU
interface only after `wake` succeeds. A read-only `ProcessorSleep` returns
`Ok(false)` from `sleep` after any pending wake. Each direction uses
its own `Timeouts::waker` bound.

Serialize a `Distributor::route` request for its INTID until it completes
or is dropped, keeping the distributor mapped. On cancellation or timeout
before the `IROUTER` write, ordered `ISENABLER` readback confirms the
temporary disable at the distributor before restoring the prior enable.
An initially masked interrupt stays masked. Abort leaves the destination
unchanged and gives no guarantee of CPU-interface quiescence. A completed
reroute waits for `RWP` to clear even for an earlier `mask_nowait`,
then verifies the new destination before unmasking. A partially changed
destination must read back as restored before the old route can be enabled.
If recovery writes fail, query `routing` and `is_enabled` before retrying.
A dropped future cannot report a failed restore. Use ordered Device-nGnRE
or stronger MMIO and the platform's required barriers. See
[Arm IHI 0069G](https://www.scs.stanford.edu/~zyedidia/docs/arm/gic_v3.pdf),
section 12.1.3, `GICD_CTLR.RWP` and `GICR_WAKER`.

The control futures are `Send` with `Send + Sync` registers. In
`tests/send.rs` distributor `route` uses 456 bytes, redistributor `wake`
and `sleep` 440 each, `init` and `mask` 424 each. Local partition `enable`
and `mask` use 480 and 448 bytes.

The model (`drivers/irq/gic/model`) is a GICv3 distributor with per-PE
redistributor frames and a system-register CPU interface reached through
`ModelCpuIf`, and a GICv2 with banked registers and an MMIO CPU interface.
`GicModel::with_affinities` assigns the four affinity fields per PE so
frame discovery, PPI partitions, SPI routing and SGI delivery can all be
tested on clustered CPUs.
It signals the highest-priority pending interrupt under the priority mask
and running priority, keeps level interrupts pending while their line is
high, models EOI mode 0 and 1, the non-secure priority views, RWP and
WAKER settling in virtual time (the model catches up with `sim::catch_up` at every access), and
injects stuck RWP, stuck or read-only `GICR_WAKER`, a locked `SRE`, a
fixed PPI configuration and a vanished GIC. It decodes the interrupt banks
(`IGROUPR` … `ICFGR`, GICv2 `ITARGETSR`, `IROUTER`) with `hw::regmap::lookup`
over the driver's `GICD` / `GICV2_DIST` maps, so bank sizes and strides are
the maps' `array(count, stride)` rows; its behaviour is written independently.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::intid` | T3 | Kani `ranges_and_locate` (every INTID below 2^24: range and bank slot agree with Linux's boundaries), `bank_positions` (bit/`ICFGR` positions name exactly the slot; `Trigger::apply` changes one bit), `typer_decoding` (every `GICD_TYPER`: line and ESPI counts, `dist_has` exact), `rdist_ppis` (every `GICR_TYPER`); proptests `locate_is_injective_and_in_bounds`, `trigger_apply_touches_one_bit` |
| `wire::affinity` | T3 | Kani `affinity_and_sgi1r` (every `MPIDR`: affinity layout, `GICR_TYPER` packing, every `SGI1R` field and no reserved bit); proptests `target_lists_cover_exactly` (every target in exactly one write, decode gives back the set), `typer_affinity_roundtrips` |
| `wire::prio` | T3 | Kani `priorities` (non-secure view round trip, probe bit, AP register count, `gic_prio_init` table) |
| `quirks` | T1 | both tables matched against IIDRs and firmware descriptions (HIP06/07, Cavium masks, GIC-700 variants, T241 SoC id, MSM8996/ASR/non-coherent node rows, RK3399 machine check, PL390 on EMEV2) |
| `Distributor`, `Redistributor`, `CpuInterface` bring-up | T2 | register order of `gic_dist_init` (disable, Group 1, level, priority, deactivate, disable, enable `ARE_NS\|G1A\|G1`, route every SPI) and of the redistributor (wake, Group 1, priorities); the system-register write sequence of `gic_enable_sre` + `gic_has_group0` + `gic_cpu_sys_reg_init` for 5 and 8 priority bits and both EOI modes; security-enabled priority shifting delivering at the right CPU priority; the RK3399 DS workaround; redistributor search by affinity, stride, `Last`, single regions |
| Delivery | T2 | a level timer PPI taken once per assertion and again while still high; edge SPIs latched and taken in priority then INTID order; preemption by a higher priority; the priority mask; split EOI (priority drop at ack, deactivation at EOI) and `deactivate_unhandled`; SPI routing to a second PE with the mask/`IROUTER`/unmask order; SGIs to another PE and to both; the 2941627 decision; proptest `delivery_is_ordered_and_exactly_once` (random SPI sets and priorities, both EOI modes) |
| GICv2 | T2 | `gic_dist_init` order, `ITARGETSR` replication, timer PPI, self-SGI with source CPU, targeted SGI, SPI targeted at CPU 1 only, `EOImodeNS`, `gic_cpu_if_down`, the EMEV2 read-modify-write |
| Interrupted transitions | T2 | Cancelled CPU power transitions in both directions, read-only control, aborted SPI reroutes with a pending edge, outstanding masks, lost writes and failed partial route repair |
| Fault handling | T2 | RWP stuck (distributor and redistributor) → `Timeout { waiting_for: DistRwp / RedistRwp }` at the bound; a redistributor that never wakes → `RedistWake`, reported as a `Waited` event; `mask_nowait` returns at once with RWP stuck and only `wait_rwp` times out; MSM8996 never touches `GICR_WAKER`; `SRE` locked → `Unsupported::SreDisabled`; a fixed PPI → `Ok(false)` as Linux warns; a GICv2 where a GICv3 was expected → `NotGicV3`; vanished before and after attach → `Gone`; Cavium never reads `TYPER2`; `nASSGIreq` set where offered |
| Audits (`tests/audit.rs`) | T2 | `probe::audit::fences` and `audit::sync` clean against `GICD`, `GICR` and `GICV2_DIST` over GICv3 bring-up and a GICv2 SGI sent after a DMA write (the `SOFTINT` fence); surprise removal (`probe::Faulty` + `GoneAfter`) at every access of GICv3 bring-up on PE 1 (the redistributor walk steps a frame) and of GICv2 bring-up, plus a proptest over a GIC with 1020 SPIs: always `Error::Gone` (never a timeout, "no redistributor", a refused trigger or an all-ones `GICD_TYPER` taken for 1020 SPIs), `Ok` only when nothing but trailing writes was lost |
| Whole stack | T2+ | `gic_wasm_demo` under `wasmtime` (two PEs, PPI, routed SPI, SGI, then GICv2); `boot-qemu` `gic_timer_irq` on QEMU 11.1.2 `virt,gic-version=3` and `gic-version=2`: Linux's bring-up, the virtual timer's PPI 27 raised by `halos-arm-timer` and acknowledged ~1.1 ms after arming, an SGI to self, a software-pended SPI, each EOId, the timer line dropping once masked |

`scripts/kani.sh -p halos-gic`: 8 harnesses, 0 failures. 72 driver tests
(unit, scenario/fault, audit, property and `Send`) plus 5 in the model. Miri runs the
unit tests clean (`MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-gic
--lib`; proptest's failure persistence needs `getcwd`). The `no_std`,
no-`unsafe`, no-allocation claim is checked by the `wasm32-unknown-unknown`
and `x86_64-unknown-none` builds.

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-gic` (criterion; registers in plain memory: a `Cell`
system-register file for `CpuIf`, `ArrayMmio` for MMIO; x86_64, release;
measured on a host busy with other builds, so upper bounds):

| Operation | Time |
|-----------|------|
| GICv3 acknowledge + EOI, EOI mode 0 (IAR read, special check, EOIR write) | 5.6 ns |
| GICv3 acknowledge + EOI, EOI mode 1 (IAR, EOIR, DIR) | 5.4 ns |
| GICv3 acknowledge, spurious | 4.7 ns |
| SPI enable + `mask_nowait` (two stores) | 3.2 ns |
| SGI to four PEs in one cluster (fence, one `SGI1R` write) | 4.8 ns |
| `ICC_SGI1R_EL1` encode | 1.5 ns |
| target lists for 8 PEs in 2 clusters | 9.6 ns |
| GICv2 acknowledge + EOI | 5.9 ns |

On hardware the cost is the system-register or MMIO accesses themselves;
the driver adds the special-INTID compare and nothing else.

## Integrating

See the "Wiring it into a kernel" section of `src/lib.rs`. A bare-metal
`CpuIf` is a dozen `mrs`/`msr` one-liners (`icc_iar1_el1`, `icc_eoir1_el1`,
...; `boot-qemu`'s `scenarios/gic.rs` has one), with `isb` after the writes
Linux follows with one. Take the INTIDs from firmware with
`wire::intid::from_dt`; the arch timer's PPIs come from
`arm_timer::Ppis`.

For private interrupts shared by multiple clients, supply the disjoint
CPU affinities from firmware to [`partition::Partitions`](src/partition.rs).
Each entry holds its own client and trigger. `bind` checks the cached
redistributor affinity once. An unassigned CPU has no local binding.
`Local::enable` waits for the mask, verifies the trigger and enables
only this PE. A fixed trigger that disagrees with the request leaves
the line masked. Call `dispatch` with the acknowledged INTID, drain
the selected source and complete EOI. See the
[PMU test](../../perf/arm-pmu/tests/ppi.rs) and the Linux
[per-CPU interrupt domain](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/irqchip/irq-partition-percpu.c).

For early wake diagnostics such as `exynos_show_wakeup_reason`, use
`Distributor::pending_spis` with the caller's word count. The capture
starts at GICD_ISPENDR1, skips private interrupts and samples masked
lines without acknowledging them. The last word excludes reserved INTIDs.

## Known gaps

* The model decodes the per-interrupt bank ranges (`0x080..=0x3ff`, ...)
  with hex range patterns; its single registers come from the `regs` maps.
* The class of a CPU is set by secure firmware. The caller asks for it with
  `scm::service::gic_cpu_class` over [qcom-scm](../../security/qcom-scm/);
  `tests/classes.rs` runs both together. Which affinity masks become
  shared is policy of the caller.
* LPIs and the ITS are in `halos-gic-its`. No GICv4 vPEs or MBIs (`GICD_TYPER.LPIS` is reported, nothing
  more); no pseudo-NMIs (`gic_irq_nmi_setup`, priority masking with
  `GICV3_PRIO_NMI`), though `Priorities` carries `dist_prio_nmi`.
* NVIDIA T241-FABRIC-4: the quirk is matched but the per-chip alias frames
  for SPI state reads are not implemented; a T241 caller must not rely on
  `is_pending`/`is_active` for SPIs.
* The caller parses ACPI tables or resolves firmware CPU references.
  `rdist::find` takes the region the caller found.
* GICv2: no cascaded secondary GICs, no non-banked ("frankengic") per-CPU
  offsets, no `gic_check_eoimode`'s 64 KiB-aliased region detection (the
  caller passes the region size), no CPU migration (`gic_migrate_target`).
* `GICD_IROUTER` is written with `Mmio::write64`, whose default is two
  32-bit writes (allowed by the architecture); callers with native 64-bit
  MMIO get one access.
* Power management save/restore (`gic_dist_save`/`restore` and friends) is
  not provided beyond `stop`/`sleep`/`wake`.
* All-ones detection relies on reserved or architecturally impossible
  values (`GICD_TYPER`/`TYPER2`/`IIDR`, `GICR_PIDR2`/`TYPER`, `IROUTER`
  bits 40..63, `ITARGETSR`'s single banked bit, `GICC_CTLR`, an `ICFGR`
  read-back that differs from the write); data-path reads of the bit
  banks and priorities (`is_enabled`, `is_pending`, `priority`) are not
  checked. The system-register CPU interface cannot leave.
* `v2::Distributor::send_sgi_self` issues no barrier: the target is the
  sending CPU, which sees its own stores in program order (Linux has no
  self-only path; `gic_ipi_send_mask` always `dmb(ishst)`s).

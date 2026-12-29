# halos-apic

A pure, verified, `no_std` driver for the x86 Advanced Programmable
Interrupt Controllers: the **local APIC** in xAPIC (MMIO) and x2APIC (MSR)
modes, with its timer (one-shot, periodic, TSC-deadline) and
inter-processor interrupts including the INIT/STARTUP sequence, and the
**I/O APIC** (redirection table, masking, level and edge inputs, both EOI
paths). It is the hardware knowledge of Linux `arch/x86/kernel/apic` as
plain data and register sequences, with every effect behind a trait the
caller implements. No allocation, no locks, no atomics, no `unsafe`.

The x2APIC register file and the TSC-deadline timer are MSRs. A crate that
forbids `unsafe` and builds for wasm cannot execute `rdmsr`/`wrmsr`, so
they go through a caller-implemented `Msr` trait, as `halos-gic` takes its
`ICC_*_EL1` system registers through `CpuIf`: inline assembly on bare
metal (`harness/scenarios/src/apic.rs`), trap handlers in a
hypervisor, `apic_model::ModelMsr` in tests.

Interrupt *routing policy* (vector allocation, affinity, which CPU) is the
caller's. This crate owns the register protocols and Linux's sequences.

## Scope

| Implemented | Where |
|-------------|-------|
| `APIC_*` offsets and fields (`apicdef.h`), the x2APIC MSR mapping, `MSR_IA32_APICBASE`/`TSC_DEADLINE`/`ARCH_CAPABILITIES`/`XAPIC_DISABLE_STATUS`, the I/O APIC index/data/EOI registers and `IO_APIC_reg_0x`, `IO_APIC_route_entry`, `x86_msi_addr_lo`/`x86_msi_data` | `regs.rs` |
| Linux's fixed vectors, `ISA_IRQ_VECTOR`, IRR/ISR/TMR positions, `apic_find_highest_vector`, the processor-priority rule | `wire/vector.rs` |
| `__prepare_ICR`, the IPI as both ICR formats (xAPIC `ICR`+`ICR2`, x2APIC 64-bit) and back, INIT assert/de-assert, STARTUP | `wire/icr.rs` |
| Redirection entries as a typed `Route` (with `virt_destid_8_14`), `mp_preconfigure_entry`'s masking rule, the virtual-wire entry, `ioapic_setup_msg_from_msi` | `wire/rte.rs` |
| `__irq_msi_compose_msg` / `x86_msi_msg_get_destid` (the MSI message any PCI driver on x86 needs) | `wire/msi.rs` |
| MP/ACPI INTI flags: `irq_active_low`, `irq_is_level`, EISA ELCR, the PCI default | `wire/inti.rs` |
| x2APIC logical IDs and the per-cluster IPI collapse of `x2apic_cluster.c` | `wire/cluster.rs` |
| `APIC_TDR_DIV_*`, `APIC_DIVISOR`, `TSC_DIVISOR`, ns ↔ counts, the calibration result and its sanity bound, `lapic_next_deadline`'s target | `wire/timer.rs` |
| CPUID vendor/family/model/stepping and the APIC feature bits | `wire/cpuid.rs` |
| `deadline_match[]` + `apic_validate_deadline_timer`, `modern_apic`, `smp_set_init_udelay` as a `flags!` set keyed on the CPU | `quirks.rs` |
| `Config::for_cpu` / `for_regs` (Linux's defaults for a CPU, reading `APIC_LVR`), `Timeouts::LINUX` / `LINUX_LEGACY` | `ctrl.rs` |
| The two register interfaces behind `Transport`: `XApic<M: Mmio>` (`native_apic_mem_*`), `X2Apic<R: Msr>` (`native_apic_msr_*`, with its read-only-register rules and `weak_wrmsr_fence`) | `transport.rs`, `msr.rs` |
| `check_x2apic`, `x2apic_hw_locked`, `__x2apic_enable`, `__x2apic_disable` (through the disabled state), `apic_force_enable` | `mode.rs` |
| `LocalApic`: attach (`LVR`, `maxlvt`, ID), `clear_local_APIC`, `apic_soft_disable`, `setup_local_APIC` + `end_local_APIC_setup` (stale ISR EOI, TPR, SPIV, LINT0/LINT1 choices, `lapic_setup_esr`), `init_bsp_APIC`, `disconnect_bsp_APIC`, EOI, `ioapic_ack_level`'s TMR check, `handle_spurious_interrupt`, `sysvec_error_interrupt`, IRR/ISR/TMR/TPR/PPR | `lapic.rs` |
| IPIs: non-blocking send (`Busy` where Linux spins), bounded send, mask sequences, x2APIC `SELF_IPI`, cluster mode, `wakeup_secondary_cpu_via_init`, `sync_Arb_IDs` | `ipi.rs` |
| `Timer`: `calibrate_APIC_clock` (polled), `__setup_APIC_LVTT` (one-shot, periodic, TSC-deadline with its `mfence`), `lapic_next_event`, `lapic_next_deadline`, `lapic_timer_shutdown` (AMD erratum 411 belt and braces) | `timer.rs` |
| `IoApic`: `mp_register_ioapic`'s checks, entry read/write in Linux's word orders, mask (+ sync read)/unmask, `__eoi_ioapic_pin` (EOI register, or the mask+edge rewrite before version 0x20), `clear_IO_APIC_pin`/`clear_IO_APIC`, the ExtINT search, `native_restore_boot_irq_mode`, save/mask/restore, `io_apic_unique_id`'s write-and-verify, GSI → pin | `ioapic.rs` |

### Linux files covered

* `arch/x86/kernel/apic/apic.c`: `lapic_get_version`, `lapic_is_integrated`, `modern_apic`, `native_apic_icr_write/read`, `lapic_get_maxlvt`, `__setup_APIC_LVTT`, `lapic_next_event`, `lapic_next_deadline`, `lapic_timer_shutdown`, `lapic_timer_set_periodic/oneshot`, `deadline_match[]`, `apic_validate_deadline_timer`, `calibrate_APIC_clock` (the result, its sanity bound and the polled measurement), `clear_local_APIC`, `apic_soft_disable`, `disable_local_APIC`, `sync_Arb_IDs`, `init_bsp_APIC`, `lapic_setup_esr`, `apic_check_and_eoi_isr`, `apic_clear_isr`, `setup_local_APIC`, `end_local_APIC_setup`, `x2apic_hw_locked`, `__x2apic_disable`, `__x2apic_enable`, `x2apic_disable`, `check_x2apic`, `apic_force_enable`, `handle_spurious_interrupt`, `sysvec_error_interrupt`, `disconnect_bsp_APIC`, `__irq_msi_compose_msg`, `x86_msi_msg_get_destid`.
* `arch/x86/kernel/apic/io_apic.c`: `io_apic_eoi`, `native_io_apic_read`, `io_apic_write`, `__ioapic_read_entry`, `__ioapic_write_entry`, `ioapic_mask_entry`, `io_apic_modify_irq` + `io_apic_sync` (mask/unmask), `__eoi_ioapic_pin`, `clear_IO_APIC_pin`, `clear_IO_APIC`, `save/mask/restore_ioapic_entries`, `irq_active_low`, `irq_is_level`, `EISA_ELCR`'s use, `enable_IO_APIC`'s ExtINT search, `native_restore_boot_irq_mode`, `io_apic_level_ack_pending`, `ioapic_ack_level` (TMR check), `ioapic_setup_msg_from_msi`, `ioapic_irq_get_chip_state`, `io_apic_get_redir_entries`, `io_apic_unique_id` (write-and-verify), `io_apic_get_version`, `bad_ioapic_register`, `mp_find_ioapic_pin`, `mp_irqdomain_get_attr`'s default, `mp_preconfigure_entry`.
* `arch/x86/kernel/apic/ipi.c`: `apic_mem_wait_icr_idle(_timeout)`, `__default_send_IPI_shortcut`, `__default_send_IPI_dest_field`, `default_send_IPI_single_phys`, `default_send_IPI_mask_sequence_phys`, `default_send_IPI_mask_allbutself_phys`, `default_send_IPI_all/allbutself/self`; `local.h` `__prepare_ICR`.
* `arch/x86/kernel/apic/x2apic_phys.c`, `x2apic_cluster.c`, `apic_flat_64.c`: the physical x2APIC and physical-flat drivers' register access, `x2apic_send_IPI*`, cluster collapse, `x2apic_get_apic_id`/`physflat_get_apic_id`.
* `arch/x86/kernel/smpboot.c`: `send_init_sequence`, `wakeup_secondary_cpu_via_init`, `smp_set_init_udelay`.
* `arch/x86/include/asm/{apicdef.h,io_apic.h,msi.h,apic.h,irq_vectors.h,msr-index.h,intel-family.h}` for every name, bit and constant.

## Layout and ownership

```text
src/lib.rs        crate docs: layers, ownership, lifecycle, kernel wiring
src/regs.rs       hw::regs! maps LAPIC and IOAPIC (Reg consts + RegMaps the model and tracers read) and bit fields
src/wire/         vector icr rte msi inti cluster timer cpuid: pure, usable alone
src/msr.rs        the Msr trait, NoMsr
src/transport.rs  the Transport trait, XApic<M>, X2Apic<R>
src/mode.rs       MSR_IA32_APICBASE states and transitions
src/quirks.rs     Quirks (hw::flags!), DEADLINE_ERRATA, modern_apic, init_udelay_us
src/ctrl.rs       Config (for_cpu, for_regs), Timeouts::LINUX / LINUX_LEGACY, ExtNmi
src/lapic.rs      LocalApic<X: Transport>
src/ipi.rs        IPIs and the AP start sequence (impl LocalApic)
src/timer.rs      Timer<X: Transport, R: Msr>
src/ioapic.rs     IoApic<M: Mmio>
src/error.rs      hw::errors! vocabulary: Wait, Invalid, Unsupported, Fault { Busy, Delivery(Esr), RemoteIrrStuck } (Error = hw::Error<Vocab>)
src/proofs.rs     Kani harnesses (cfg(kani))
tests/            scenario tests against halos-apic-model through halos-sim
benches/          criterion data-path benchmark
```

Carved by who touches the registers, not by `struct apic`:

* **`LocalApic`**: one per CPU, on that CPU. After attach every method
  takes `&self`: the registers are the CPU's own, the data path (`eoi`,
  `try_send`) runs from interrupt context in the middle of control-path
  code, and the only software state is the configuration fixed at attach.
* **`Timer`**: the CPU's clockevent, over a second handle to the same
  registers (`&X` is a `Transport`) and an `Msr` for the deadline. It owns
  `LVTT`/`TDCR`/`TMICT` and its mode: `&mut self` to change mode, `&self`
  to arm.
* **`IoApic`**: one per chip, shared by every CPU. Every method but
  `set_id` takes `&self`; the caller provides Linux's `ioapic_lock` per
  I/O APIC, because an indirect access is an index write then a data
  access (`IOREGSEL`/`IOWIN`) another context must not interleave, and
  `mask`/`unmask` and the pre-0x20 `eoi` (read the entry, rewrite it
  masked and edge, restore it) are read-modify-writes of an entry. The
  invariant is documented on the type instead of hidden behind a `&mut`
  borrow a multi-CPU caller would have to defeat anyway; from version
  0x20 `eoi` is one store and needs no exclusion.
* **`mode`**: `MSR_IA32_APICBASE` transitions are free functions over the
  caller's `Msr`, once per CPU at boot.

The xAPIC `ICR` busy bit is the one place Linux spins in a data path
(`apic_mem_wait_icr_idle`). Here `try_send` returns `Fault::Busy` and the
caller retries or calls the `async` `send`, which polls under
`Timeouts::icr_idle` (100 ms, Linux's NMI bound); an `ICR` reading all
ones is `Error::Gone` at once. Fences are the driver's: every send
issues `Fence::DmaWrite` (the sender's stores before the IPI), the x2APIC
transport adds `weak_wrmsr_fence()` through the `Msr`, and the TSC-deadline
`LVTT` write is followed by `Fence::Full` (Linux's `mfence`).

The model (`drivers/irq/apic/model`) is up to eight local APICs sharing
one xAPIC page (select the CPU like a banked register) and reachable as
x2APIC MSRs through `ModelMsr`, plus one I/O APIC. It implements IRR/ISR/
TMR, TPR/PPR, the CPU's acceptance of the highest deliverable vector, EOI
with the broadcast to the I/O APIC (suppressed by directed EOI), ESR's
write-to-latch, every IPI mode/destination/shorthand (flat, cluster and
x2APIC cluster logical destinations), INIT resetting an AP, STARTUP only
after INIT, the xAPIC busy bit held for a configurable time, one-shot/
periodic/TSC-deadline timers under virtual time (caught up at every access with `sim::catch_up`: the timers raise IRR bits as time passes, which is state, so the model keeps its tick; register offsets come from the driver's `regs!` maps),
`MSR_IA32_APICBASE`'s state machine with illegal transitions and accesses
counted as #GP, and on the I/O APIC side edge and level inputs with
polarity, remote IRR, the EOI register and the edge-rewrite trick of
pre-0x20 parts. Faults: ICR stuck busy, remote IRR stuck, a level
interrupt delivered as edge (82093AA erratum), a CPU that ignores IPIs,
vanished.

## Verification

| Component | Tier | How |
|-----------|------|-----|
| `wire::vector` | T3 | Kani `vector_positions` (every vector: one register, one bit), `highest_vector_is_maximal` (every IRR image), `processor_priority_rule` (every TPR and ISRV); proptest `highest_is_the_maximum` |
| `wire::icr` | T3 | Kani `icr_encodings` (every IPI: both formats round-trip, xAPIC refuses exactly IDs > 255, no status/reserved bit, `__prepare_ICR`); proptests `encodings_roundtrip`, `prepare_icr_is_ipi_to` |
| `wire::rte` | T3 | Kani `rte_encodings` (every route: round trip under any status bits, reserved bits zero, refusals exact); proptest `encode_decode_roundtrip` |
| `wire::msi` | T3 | Kani `msi_messages` (every destination/vector; the I/O APIC entry built from the message targets the same); proptest `compose_decode_roundtrip` |
| `wire::inti` | T3 | Kani `inti_flags` (every flag word on every bus against Linux's switch) |
| `wire::cluster` | T3 | Kani `x2apic_logical_ids` (every 20-bit APIC ID); proptest `cover_exactly` (every ID in exactly one destination) |
| `wire::timer` | T3/T1 | Kani `divide_codes` (every divide value and `TDCR`), `deadline_target`; the 128-bit ns ↔ count conversions by proptest `conversions_are_monotone_and_close` (CBMC's 128-bit division is outside the gate's budget) |
| `wire::cpuid` | T3 | Kani `cpuid_signatures` (every signature whose family fits a byte) |
| `quirks`, `ctrl`, `mode` | T1 | `deadline_match[]` rows and microcode thresholds, hypervisor trust, `modern_apic`, `init_udelay`; `Config::for_cpu/for_regs`; every `APIC_BASE` transition, lock detection, refusals |
| `LocalApic` set-up and tear-down | T2 | `setup_local_APIC`'s register order (soft-disable, TPR, ISR EOIs, SPIV, LINT0, LINT1, ESR clear, LVTERR, ESR clear) and the LINT0/LINT1 choices (BSP, AP, PIC mode, `apic_extnmi`); stale ISR EOId once per bit and IRR warned; `clear_local_APIC` with `LVTERR` first; soft disable; virtual wire; disconnect; the same over x2APIC MSRs with no #GP |
| IPIs | T2 | shorthand (no `ICR2`) vs. addressed (`ICR2` then `ICR`), fence before the write; physical, all, all-but-self, NMI; illegal vector refused (and the APIC's `SENDILL`/error vector when forced); `SEND_ACC` to nobody; `Busy` then `send` waiting out a 250 µs busy bit; stuck ICR → `Timeout { IcrIdle }` at 100 ms, reported as `Event::Waited` with no driver log; INIT/INIT/STARTUP/STARTUP with modern and legacy (10 ms) timing; delivery error to a dead CPU; `sync_Arb_IDs` only on legacy APICs; x2APIC `SELF_IPI`, physical with `weak_wrmsr_fence`, cluster collapse (one write per cluster) |
| `Timer` | T2 | calibration to the model's 1 GHz (and `__setup_APIC_LVTT`'s writes), "too slow" refusal; one-shot fires once at 1 ms; periodic reloads 5×; shutdown; mode changes reported as `Event::Entered` (`TimerMode` is `staged!`); TSC-deadline: LVTT mode, `mfence`, no divide writes, deadline = TSC + 8·delta, fires and disarms, shutdown zeroes the MSR; deadline over x2APIC |
| `IoApic` | T2 | level pin: masked until unmasked, IRR+TMR+remote IRR, EOI broadcast clears it; level-as-edge needs the I/O APIC EOI (`eoi_level` says so); version 0x11 EOI by masked-edge rewrite in Linux's word order; edge pins fire on rising edges only, lost while masked; `clear_IO_APIC` unsticks a fired level pin, leaves SMI pins, reports a stuck remote IRR; virtual-wire entry delivers ExtINT; save/mask/restore; ID write-and-verify; argument checks; extended destination IDs |
| Properties through driver + model | T2 | `delivery_is_ordered_and_exactly_once` (random self-IPI sets under random TPR: each deliverable vector taken once, above the PPR it was taken at, EOI ends the highest; the rest stay requested); `redirection_entries_roundtrip` |
| Faults | T2 | spurious vector / acked / not pending; illegal vector from the I/O APIC → `RECVILL` through the error vector; vanished before attach and after (`Error::Gone`, no wait); firmware-enabled x2APIC; locked x2APIC refuses to leave |
| Audits (`tests/audit.rs`) | T2 | `probe::audit::fences` and `audit::sync` clean against `LAPIC` and `IOAPIC` over bring-up, routing, IPIs, AP start, calibration and EOI; surprise removal (`probe::Faulty` + `GoneAfter`) at every access of that bring-up: always `Error::Gone` (never a timeout, a delivery fault, a stuck remote IRR or a decoded all-ones register), `Ok` only when nothing but trailing writes was lost, and then equal to the intact result |
| Whole stack | T2+ | `apic_wasm_demo` under `wasmtime`; `boot-qemu-x86` `apic_ioapic_timer_ipi_delivery` on QEMU 11.1.2 q35 (below) |

`scripts/kani.sh -p halos-apic`: 11 harnesses, 0 failures (7 s). 76 tests
(24 unit, 48 scenario/fault/audit/property, 4 in the model). Miri runs the unit
tests clean (`MIRIFLAGS=-Zmiri-disable-isolation miri test -p halos-apic
--lib`). The `no_std`, no-`unsafe`, no-allocation claim is checked by the
`wasm32-unknown-unknown` and `x86_64-unknown-none` builds.

### On QEMU

`scripts/qemu-run-x86.sh` (feature `apic`, on by default), QEMU 11.1.2
TCG, `-cpu qemu64` (reported as AMD family 0xf): with `IF` = 0 the
driver runs `setup_local_APIC`, saves and clears the I/O APIC, routes
HPET timer 2 (route capability `0xff0104`) level-triggered to pin 16 →
vector 0x40; the vector reaches IRR 1.00 ms after arming (judged on the
HPET's own counter: at least 1 ms of HPET ticks, so a descheduled vCPU
cannot fail it) with TMR and
remote IRR set; a scenario IDT and one `sti; nop; cli` let the CPU take it
(IRR → ISR); the HPET status is acknowledged and the driver's EOI
broadcast clears remote IRR. A self IPI is taken the same way. The LAPIC
timer calibrates to 999.6 MHz over 20 ms (QEMU's 1 GHz APIC clock) and a
1 ms one-shot fires after 1.0 ms (asserted as `TMCCT` at zero when it
is pending, not against the wall clock, whose calibration a loaded host
may have stalled). The entries are restored and the APIC
handed back in virtual-wire mode. `qemu64` has neither x2APIC nor the
TSC-deadline timer; with `-- -cpu qemu64,+x2apic` (or `-cpu max`) the
scenario also switches to x2APIC, takes a `SELF_IPI` and EOIs over MSRs,
and returns to xAPIC through the disabled state. TCG does not offer
`tsc-deadline` at all, so that mode is model-tested only.

## Performance

Measured before cohesion pass 4 and not re-run since.

`cargo bench -p halos-apic` (criterion; registers in plain memory:
`ArrayMmio` for the xAPIC page and the I/O APIC window, a `Cell` MSR file
for `Msr`; x86_64, release; measured on a host busy with other builds, so
upper bounds):

| Operation | Time | Code |
|-----------|------|------|
| xAPIC EOI | 1.1 ns | one store |
| xAPIC `eoi_level` (TMR read + EOI) | 1.5 ns | one load, one store |
| xAPIC IPI, physical (busy check, `ICR2`, `ICR`) | 1.7 ns | one byte load + test, two stores |
| xAPIC IPI, self (shorthand) | 2.3 ns | one load, one store |
| x2APIC EOI | 0.45 ns | one `wrmsr` |
| x2APIC IPI, physical (fence, one 64-bit write) | 1.6 ns | `wrmsr_fence` + one `wrmsr` |
| x2APIC IPI, self (`SELF_IPI`) | 5.8 ns | one `wrmsr` (bench closure overhead) |
| timer arm, one-shot (`TMICT`) | 0.45 ns | one store |
| timer arm, TSC-deadline (`rdtsc`, `wrmsr`) | 0.66 ns | |
| I/O APIC EOI (register) | 1.4 ns | one store |
| I/O APIC mask + unmask | 2.8 ns | two index/data pairs each + sync read |
| ICR encode (x2APIC) | 0.9 ns | |
| redirection entry encode | 6.4 ns | 6 instructions (`objdump`); the rest is the bench closure |
| MSI compose | 4.4 ns | |

On hardware the cost is the uncached store or the `wrmsr` itself; the
driver adds a vector check and (xAPIC) the busy-bit load.

## Integrating

See "Wiring it into a kernel" in `src/lib.rs`. A bare-metal `Msr` is three
one-liners (`rdmsr`, `wrmsr`, `mfence; lfence`) plus `rdtsc`;
`boot-qemu-x86`'s `scenarios/apic.rs` has one, and reads CPUID for
`Features::from_cpuid` / `CpuId::from_signature`. Take the I/O APIC
address, GSI base and interrupt source overrides from the MADT and decode
override flags with `wire::inti::decode`. On interrupt entry for vector
`v`: handle it, then `apic.eoi()` (edge, IPI, timer) or, for a
level-triggered I/O APIC source, `if apic.eoi_level(v) { io.eoi(pin, v) }`.

### Embedding

* Generic over exactly what each value touches: `LocalApic<X: Transport>`,
  `Timer<X: Transport, R: Msr>`, `IoApic<M: Mmio>`. Interrupt-entry
  methods (`eoi`, `eoi_level`, `handle_spurious`, `handle_error`,
  `IoApic::eoi`) take no environment at all; `try_send`/`send_cluster` take
  only `B: Barrier` (the fence before the IPI); `setup` and `clear_all`
  take `Diag` (they log what Linux logs); the waits (`send`, `start_ap`,
  `sync_arb_ids`, `Timer::calibrate`) take `Sleep + Barrier + Diag`; timer
  mode changes take `Barrier + Diag`.
* Control futures are `Send` when the transport is `Sync` (they borrow
  the APIC) and the `Msr` is `Send` (`tests/bringup.rs::control_futures_are_send`).
  Sizes in a debug build: `send` 288 bytes, `start_ap` 400, `calibrate` 64.
* Every wait is labelled (`Wait::IcrIdle`) and every timer mode change goes
  through `hw::lifecycle::enter` (`apic: Off -> OneShot (Running)`), so an
  observing `Diag::event` sees them; the driver logs no timeouts.
* No `IrqHandle`/`take_irq`. A local APIC has no cause register to read
  and acknowledge: the vector *is* the cause, the CPU's acceptance moves
  it from IRR to ISR, and the acknowledgement is one `EOI` store. The
  methods an interrupt handler needs (`eoi`, `eoi_level`, `handle_error`,
  which reads `ESR` and EOIs, `handle_spurious`) are already `&self` on
  the per-CPU `LocalApic` with no `hal`, which is what an `IrqHandle`
  would give; a second type would only duplicate them. The I/O APIC's
  remote IRR is state the EOI clears, not a cause to read.

## Known gaps

* ACPI/MP table parsing (MADT, interrupt source overrides) is the
  caller's; so is vector allocation and affinity (`vector.c`), irq
  domains and the clockevents/hotplug plumbing.
* Interrupt remapping (IR-format entries, `ioapic_ir_ack_level`) belongs
  to an IOMMU driver; `Rte` models the compatibility format only.
* 32-bit-only paths: the 82489DX (`I82489DX_BASE_DIVIDER` is honoured,
  but no 82489DX-specific init), the Pentium 11AP `xchg` write
  (`X86_BUG_11AP`), logical flat/cluster xAPIC destination modes
  (`default_init_apic_ldr`; Linux 64-bit uses physical flat), the
  `io_apic_get_unique_id` ID allocation (only its write-and-verify is
  here), PIC-mode IMCR switching.
* AMD extended LVTs (`setup_APIC_eilvt`), thermal/CMCI/perf LVT
  programming (only masked by `clear`), `apic_pm` suspend/resume, the
  NMI watchdog and `hw_nmi.c`, the SEV `x2apic_savic.c` and UV/NumaChip
  variants.
* `calibrate_APIC_clock` here is the polled measurement against
  `Clock::now`; Linux's PM-timer cross-check and the jiffies verification
  pass are not implemented.
* `IoApic::mask`/`unmask` read the low word first where Linux writes its
  cached copy (one extra index/data pair); a caller that keeps the
  `Route` can use `set_route`.
* The I/O APIC `entries` count is a `u8`: a (hypothetical) 256-entry part
  reports 255.
* All-ones detection relies on reserved bits reading zero (`SPIV`,
  `TASKPRI`, `ISR`, `LVT0`, `ESR`, `TMCCT` below `TMICT`, the I/O APIC
  version register and entry low words); registers without reserved bits
  read on the data path (`IRR`, `TMR`, `IoApic::read`) are not checked.
  The x2APIC's MSRs cannot leave and are not swept.

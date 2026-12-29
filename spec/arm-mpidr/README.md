# halos-arm-mpidr

The [interrupt controller](../../drivers/irq/gic/) and
[PSCI](../../drivers/power/psci/) share the four Arm affinity levels.
The layout follows MPIDR_EL1 and Linux `arch/arm64/include/asm/cputype.h`.
Aff3 occupies bits 39 through 32. The intervening byte is outside the
hardware ID.

Use `Cpu::from_mpidr` to extract affinity from a register sample.
`Cpu::from_affinity` rejects stray attributes in a firmware target.
`Cpu::levels` returns Aff0 first. Use `packed` only for layouts with
four contiguous bytes. `group` clears lower levels for a domain lookup.

[T1 tests](tests/affinity.rs) check the packing against field masks.
[Two T3 proofs](src/proofs.rs) cover field recovery and grouping.
The host resolves logical CPU numbers and chooses the target topology.

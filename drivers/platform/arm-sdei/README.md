# halos-arm-sdei

Software Delegated Exception Interface (Arm DEN0054): events from firmware or
a hypervisor that interrupt a CPU even while its interrupts are off. The
`Controller` keeps the events of the system. The functions in `call` are for
the CPU itself, also inside of a handler.

On the Qualcomm SM8850 the conduit is `hvc`. When the watchdog bites, the
hypervisor raises event 0x40000000 on one CPU. That CPU prints its registers,
signals event 0 to each other CPU, a millisecond apart, and resets through
PSCI.

This is a new crate, as no other one has this interface. Calls go through the
`Monitor` of `halos-smccc`.

## Sources

| Part | File |
| --- | --- |
| Functions, codes | mainline `include/uapi/linux/arm_sdei.h` |
| Events, hotplug | mainline `drivers/firmware/arm_sdei.c` |
| Watchdog bite | vendor `drivers/soc/qcom/qcom_sdei.c` |

## Layout

| File | Contents |
| --- | --- |
| `src/call.rs` | one function for each call |
| `src/ctrl.rs` | events, hotplug |
| `model/` | firmware that tracks each event on each CPU |

## Verification

Model-only. No device has run this driver.

| T1 | T2 | T3 |
| --- | --- | --- |
| 1 property: controller and firmware agree after any calls | 9 [model tests](tests/) with the firmware gone at each of 22 calls | 3 [Kani proofs](src/proofs.rs): codes, version, no event lost in use |

Nothing is async. A WASI demo is in `model/examples` and a benchmark in
`benches`.

## Differences from Linux

- An unregister that was pending is done when the firmware later denies it,
  as the event is gone then. Linux returns that error.
- `cpu_up` and `cpu_down` return the first failure. Linux logs it.

## Known gaps

- The entry code is assembly of the kernel, and so is the way out:
  `call::complete` and `call::resume` only have the registers.
- Left out: binding interrupts to events and the routing of shared events,
  which Linux does not use either, and the ACPI error source on top
  (`sdei_register_ghes`).

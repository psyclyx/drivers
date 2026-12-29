# halos-psci-domain

Idle states of CPUs and of the power domains above them, entered through
PSCI in its OS initiated mode. The last CPU that goes idle in a cluster, or
in the whole CPU subsystem, asks for the state of the domain.
`Topology::CANOE` is the Qualcomm SM8850 with its C4, CL5 and SS3 states.

This is a crate of its own next to `halos-qcom-lpm`. That one has a single
shared level with the RIMPS timers and the RPM of older chips. Here domains
form a tree, and the firmware does the rest.

## Scope and sources

| Part | Linux |
| --- | --- |
| Domain states and votes | `drivers/cpuidle/cpuidle-psci.c`, `cpuidle-psci-domain.c` |
| Choice of a state | `cpu_power_down_ok()` in `drivers/pmdomain/governor.c` |
| Topology of the SM8850 | `idle-states`, `domain-idle-states` and `psci` in the device tree of the OnePlus 15 |

## Layout

| Path | Content |
| --- | --- |
| `src/table.rs` | States, domains, checks of a topology |
| `src/ctrl.rs` | Votes, plans, usage counters |
| `model/` | Firmware that knows which CPUs are awake |

## Verification

| Tier | Result |
| --- | --- |
| Tests | 11: both clusters and the system, wake-up races, hotplug, latency and wake limits, refused calls. One is a property test over random orders of idle and wake |
| Removal | The firmware goes away at each call |
| Kani | 3 harnesses: the choice of a state over any limits, the tree check, the states of the SM8850 |

The crate is model-only: it has not run on a device. Nothing is async, so
there is no future to measure.

## Known gaps

- The vendor governor predicts wake-ups from history (`qcom-cluster-lpm.c`,
  `qcom-lpm.c`). That is policy, and the caller can put its result into
  `Limits`.
- The last CPU has to send the sleep votes of RPMh and set the wake timer.
  `Plan::domains` tells when.
- When the last running CPU of a domain is unplugged, the domain stays up
  until the next CPU in it goes idle.

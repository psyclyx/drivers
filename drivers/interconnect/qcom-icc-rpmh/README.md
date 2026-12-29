# halos-qcom-icc-rpmh

## Scope

Interconnect of SM8850, after `drivers/interconnect/qcom/canoe.c`,
`icc-rpmh.c`, `bcm-voter.c` and `qnoc-qos.c` of
`android_kernel_oneplus_sm8850` (b41ca28f): all 13 providers with 228
nodes, 95 bus clock managers (BCMs) in 15 voter groups, and the QoS
settings of 38 nodes.

`qcom-icc` drives an older fabric with clock rates and SMD RPM messages.
Here paths end in votes for BCMs, so this is a separate crate.

## Layout

- `canoe` and `id`: the tables. Links and members are checked while
  compiling.
- `topology`: shortest path between two nodes, by the rule of `path_find`.
- `vote`: aggregation of the requests behind one BCM, and the split of
  commands into requests that keep a clock domain whole.
- `Direct`: votes through a coordinator for the processors and the three
  camera front ends. Camera hardware runs its active state by itself, so
  those voters use the wake and sleep sets only.
- `Arbitrated`: votes through a resource manager for PCIe and the display.
  A hardware client takes its votes on `Crm::apply`, which its owner calls.
- `qos`: static arbitration of one provider.

Bind a slot to two node numbers of the device tree and use its `port`,
an `interconnect::Path`. `group` changes several paths in one step.

Where it differs from Linux:

- Votes that did not change are not sent again.
- Votes are computed per power state. Linux forces the wake vote of a
  keepalive BCM to the minimum whenever its active vote is empty, even if
  someone asked for more after waking.
- After a failed vote the controller refuses requests until `restore`.
- A QoS write that does not read back is an error.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Rounding, batches | T3 | two Kani proofs |
| Tables, routes | T1 | model tests against the counts of `canoe.c` |
| Votes | T1 | property test against a direct evaluation |
| Boot, sharing, failure, camera, arbiters, two states in one resource, QoS | T2 | model tests |
| Path through the RSC, QoS registers | T2 | audit and removal at every access |

Also a `Send` test, a WASI demo and a Criterion benchmark.

## Known gaps

- Model-only. Nothing has run on a phone.
- The conversion factors come from the command database of the phone. The
  model invents them.
- More than 16 BCMs in one clock domain is `Unsupported::Domain`. Linux
  would split such a domain.
- `qcom,disabled-voters` and the display and camera fuses are not read:
  do not create a controller for a disabled block.
- The caller enables the QoS clocks: GCC clocks for `Aggregate` and
  `Pcie`, and the IP accelerator clock for `Aggregate`.

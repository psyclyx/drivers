# halos-qcom-rpmh-regulator

## Scope

RPMh rails after `drivers/regulator/rpmh-regulator.c` of
`android_kernel_oneplus_sm8850` (b41ca28f): `qcom,rpmh-arc-regulator`,
`-vrm-`, `-xob-` and `-pbs-regulator`. `sm8850::RAILS` describes the 83
rails of the OnePlus 15 as its production device tree does.

`qcom-rpm-regulator` sends keyed messages to the SMD RPM firmware. Here
each rail is a row of registers behind an accelerator, so this is a
separate crate.

## Layout

| Module | Contents |
|---|---|
| `rail` | rail descriptions, PMIC modes, demand to register values |
| `ctrl` | `Controller`: clients of one rail, power sets, delivery |
| `sm8850` | rail table |

A `Port` is a `regulator::Level` on ARC rails. The levels are the corner
numbers of `qcom,rpmh-regulator-levels.h`: 16 retention, 64 low SVS, 256
nominal. On the other rails it is a `regulator::demand::Consumer` with an
enable, a voltage range and a load. Other drivers name only those traits.

One physical rail is one `Controller`. The `_ao` and `_so` regulators of
the device tree are ports with `Scope::Active` and `Scope::Sleep`.

Where it differs from Linux:

- Loads of all clients add up. Linux adds within one regulator and takes
  the highest mode of the three.
- A client that lowers a voltage below what it can stand waits for the
  answer. In Linux `rpmh_regulator_check_param_max` compares millivolts
  with microvolts, and the wait never happens.
- `qcom,disable-mode` is sent. `rpmh_regulator_handle_disable_mode` sets
  the wrong valid bit.
- After a failed request the rail refuses others until `restore`.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Command order, modes | T3 | two Kani proofs |
| Aggregation | T1 | two property tests: corners, demands |
| Table, corners, modes, ranges, switches, recovery | T2 | seven model tests |
| Path through the RSC | T2 | audit and removal at every access |

The model reports an LDO that is enabled before its mode or voltage is
set. Also a `Send` test, a WASI demo and a Criterion benchmark.

## Known gaps

- Model-only. Nothing has run on a phone.
- Supplies between rails are not followed: `gfx.lvl` depends on
  `gmxc.lvl`, `mxc.lvl` on `mmcx.lvl`.
- `qcom,min-dropout-voltage` and the PMIC4 mode tables are left out. No
  rail of the phone uses them.
- Voltages are votes. RPMh offers no measured value.

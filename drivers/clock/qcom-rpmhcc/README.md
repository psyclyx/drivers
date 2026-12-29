# halos-qcom-rpmhcc

## Scope

RPMh clocks of SM8850, `qcom,canoe-rpmh-clk`, after
`canoe_rpmh_clocks` in `drivers/clk/qcom/clk-rpmh.c` of
`android_kernel_oneplus_sm8850` (b41ca28f): the crystal oscillator, ten
PMIC clock buffers and the IP accelerator clock, 25 bindings in all.

`qcom-rpmcc` votes over the SMD RPM with keyed messages. The resources,
the bindings and the transport all differ here, so this is a separate
crate.

## Layout

`clocks` maps a binding to its resource and a request to a register
value. `ctrl` looks the addresses up in the command database, adds up the
bindings that share a resource and sends what changed. `Controller` is a
`clock::Provider`: other drivers use it through `clock::Manager` and name
no RPMh type.

Where it differs from Linux:

- The first request for a clock states both power sets. Linux leaves the
  sleep set open for an active-only first user, and the clock then stays
  on in sleep.
- A rate rounds up to the next step. Linux rounds down.
- After a failed vote the controller refuses requests until `restore`.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Bindings, votes | T1, T3 | three Kani proofs |
| Shared resources, power sets | T1 | property test over random users |
| Votes, database, failure, sharing | T2 | six model tests |
| Path through the RSC | T2 | audit and removal at every access |

Also a `Send` test, a WASI demo and a Criterion benchmark.

## Known gaps

- Model-only. Nothing has run on a phone.
- Only the canoe table is present.
- Active-only votes for a rate are not possible: the IP accelerator has
  no such binding.

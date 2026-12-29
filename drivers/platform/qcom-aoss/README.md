# halos-qcom-aoss

## Scope

`power-controller@c300000` of SM8850, `qcom,aoss-qmp`: the text channel to
the always-on subsystem, after `drivers/soc/qcom/qcom_aoss.c` of
`android_kernel_oneplus_sm8850` (b41ca28f). No other crate speaks this
protocol. The doorbell is `qcom-ipcc`.

## Layout

`ctrl` opens the channel and sends messages. `Controller` implements
`rpmh::aoss::Aoss`, which other drivers use to send their own texts.
`clock` offers the clock of the trace components as a `clock::Provider`.

Where it differs from Linux:

- The message area is checked against the message RAM. If it is smaller
  than the 100 bytes Linux writes, less is written and long messages are
  refused.
- The doorbell rings after a readback of the message RAM each time. Linux
  does so for messages only.
- A message left by a dropped call is awaited before the next one.
- Answers are polled.

## Verification

| Component | Tier | Evidence |
|---|---|---|
| Message area | T3 | one Kani proof |
| Message contents | T1 | property test over printable text |
| Handshake, faults, sleep, clock | T2 | eight model tests |
| Ordering, removal | T2 | audit and removal at every access |

Also a `Send` test, a WASI demo and a Criterion benchmark.

## Known gaps

- Model-only. Nothing has run on a phone.
- The cooling devices of the Linux driver need child nodes. The device
  tree of the phone has none, so they are left out.
- The debugfs and procfs entries are left out. Their texts can be sent
  with `Aoss::send`.
- The `#power-domain-cells` of the node has no provider in this Linux
  driver either.

# pure-rpmh

What the clients of Qualcomm's RPMh share, after `include/soc/qcom/rpmh.h`,
`tcs.h` and `crm.h` and `include/linux/soc/qcom/qcom_aoss.h`.

| Interface | Implemented by | Used by |
|---|---|---|
| `Rpmh` | `qcom-rpmh-rsc` | `qcom-rpmhcc`, `qcom-rpmh-regulator`, `qcom-icc-rpmh` |
| `FastPath` | `qcom-rpmh-rsc` | the memory governor (`qcom,dcvs-fp`) |
| `crm::Crm` | `qcom-crm` | `qcom-icc-rpmh`, clock and subsystem drivers |
| `aoss::Aoss` | `qcom-aoss` | statistics, remote processors |

`subsys/rpm` is the older protocol: keyed messages to a firmware. Here a
request is an address and a value, so the two share no types. Drivers
outside the lane use `clock`, `regulator` and `interconnect` and never see
this crate.

`bcm::Vote` packs bandwidth. The model crate has a recording endpoint, a
recording resource manager and a recording mailbox for client tests.

T1: three tests, one of them a property test. T3: one Kani proof of the
packing.

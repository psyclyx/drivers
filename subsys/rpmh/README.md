# halos-rpmh

What the clients of Qualcomm's RPMh share, after `include/soc/qcom/rpmh.h`,
`tcs.h` and `crm.h` and `include/linux/soc/qcom/qcom_aoss.h`.

| Interface | Implemented by | Used by |
|---|---|---|
| `Rpmh` | `qcom-rpmh-rsc` | `qcom-rpmhcc`, `qcom-rpmh-regulator`, `qcom-icc-rpmh` |
| `FastPath` | `qcom-rpmh-rsc` | `dcvs::Memory`, the votes of the memory governor (`qcom,dcvs-fp`) |
| `crm::Crm` | `qcom-crm` | `qcom-icc-rpmh`, clock and subsystem drivers |
| `aoss::Aoss` | `qcom-aoss` | statistics, remote processors |

`subsys/rpm` is the older protocol: keyed messages to a firmware. Here a
request is an address and a value, so the two share no types. Drivers
outside the lane use `clock`, `regulator` and `interconnect` and never see
this crate.

`dcvs::Memory` turns clocks of DDR and the system cache into votes on the
fast path, after `drivers/soc/qcom/dcvs/dcvs_fp.c` of the SM8850 kernel. The
managers are `MC4` and `SH5` there, and `dcvs::Node::find` reads their address
and factors from the command database. Which clock to ask for is up to the
governor (`dcvs.c`), which this crate does not have. Linux drops the high bits
of a vote that is too large, this crate saturates it.

`bcm::Vote` packs bandwidth. The model crate has a recording endpoint, a
recording resource manager and a recording mailbox for client tests.

T1: seven tests, two of them property tests. The RSC driver has one more that
runs `dcvs::Memory` on its registers. Futures: `Memory::start` 128 bytes,
`Memory::set` 88. T3: one Kani proof of the packing.

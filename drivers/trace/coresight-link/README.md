# halos-coresight-link

ATB funnel and replicator drivers for CoreSight-400 and CoreSight-600.
Sources include the [LineageOS funnel](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-funnel.c),
[replicator](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-replicator.c) and [Exynos ETM](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/soc/gs/drivers/soc/google/debug/exynos-coresight-etm-zuma.c).
See also Arm's [priority register](https://support.arm.com/documentation/100806/0800/Programmers-model/css600-atbfunnel-prog-register-summary/css600-atbfunnel-prog-Priority-Control-register--PRIORITYCONTROL?lang=en) for the rule
that inputs must be closed before programming priorities.

A static link needs only `Routes` with a mask of connected ports.
For programmable links, give `Controller` the 4 KiB window and a
`Config`. The normal probe reads the AMBA ID. `Identity` also accepts
an ID supplied by firmware and the platform replicator binding.
Choose the hold interval and input priorities before startup. Use
`Funnel::linux` for hold time 7 or `Funnel::zuma` for 3. The retained
mask keeps selected inputs open while the link is running.

Start a sink before opening the links to it. Acquire one reference
per route, working up to the source. Stop in reverse. The driver counts
shared users independently on each port. It checks updates before
changing the count. Stop all upstream sources before suspending a link.
Suspend closes every port, including retained inputs. Resume reclaims
the device, programs the idle registers and restores each active port.
Stop discards the path counts after successful shutdown. If release of a
quiescent link fails, retrying stop completes the claim cleanup without
writing the route registers again. The host owns
topology, authorization, clocks and power.

On the SM8850, a node with `qcom,duplicate-funnel` names the registers of
another funnel. Use one `Controller` with the ports of both. Replicators
with `qcom,replicator-loses-context` need `suspend` and `resume` around a
clock stop. The register sequences in `coresight-funnel.c` and
`coresight-replicator.c` of the [SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850)
match.

Nine tests cover T1 register fields and path accounting, T2 arbitration,
shared routes, count overflow, contention and power loss. Removal audits
cover 122 funnel and 136 replicator accesses. All tests passed under
Miri. Three T3 Kani harnesses check the register fields and route
transitions. The WASI example routes two inputs through a shared output.
There are no control futures. The benchmark builds without running.
Tests use software models.

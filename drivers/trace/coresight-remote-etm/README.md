# Remote CoreSight ETM

Control a remote processor's trace source using the service instance
and SET_ETM exchange in [coresight-remote-etm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-remote-etm.c)
and [coresight-qmi.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-qmi.h). The kernel header also
names GET_ETM without supplying a response descriptor. This driver
uses the published SET_ETM request and status response. It leaves
source IDs and trace policy with the authorized firmware. The Linux
driver's local source number starts at 192 and is not an on-wire
seven-bit ATB trace ID.

Use one controller per instance. Pass the exact service key to QRTR
and bind the discovered server. Supply a dedicated packet endpoint
connected to that address. The host controls discovery, credentials,
downstream routes and clocks. Poll manually or use the async wrapper.
Rejected commands retain the previous state. Timeouts and cancelled
futures keep pending transactions so finish can resume without sending
a second request. After connection loss discard the failed endpoint
and report disconnect. The [boot-change tests](tests/session.rs)
cover both a queued command and an accepted command. An unpublished
enable can be discarded. Confirm a stop after an uncertain publication
before trying another enable. Reset is for confirmed remote resets.

## SM8850

The service can also hand a trace router with its buffer to the modem
(`assign_router`) and set the trace IDs of a source (`assign_ids`). Both
need the output off. The node `tmc-modem` (`qcom,coresight-secure-etr`) uses the
first with router 1. The host gives the buffer to the modem (VM 15, read
and write) through the secure monitor, assigns the router, sets the
trace ID bits with [qcom-qdss](../qcom-qdss/) and starts the source. To
read the buffer it takes the router back first and then the
memory. The normal driver of that router must be idle meanwhile. The references are `coresight-tmc-sec.c`
and `coresight-qmi.c` in `drivers/hwtracing/coresight` of the
[SM8850 kernel](https://github.com/OnePlusOSS/android_kernel_oneplus_sm8850).
Reading the byte counter of the modem's router is left out.

## Checks

Fourteen tests include T1 packing and session properties, T2 failed
enable and disable, malformed and duplicate replies, cancellation,
retirement and 66 removal boundaries on a modeled QRTR, GLINK, SMEM
and IPCC path. Three T3 Kani proofs check discovery and transition
rules. The WASI demo enables and stops the firmware model. Native
debug futures are Send and measured 368 bytes for execute and 336
for finish. Benchmarks compile only. No physical firmware tested.

# halos-qcom-qmi-thermal

Remote thermal zones and mitigation devices over Qualcomm QMI.
The reference drivers are
[qmi_sensors.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/qmi_sensors.c) and
[qmi_cooling.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/qmi_cooling.c). The
[QMI codec](../../../spec/qmi/src/thermal.rs) implements both v1
services. The OnePlus 15 (SM8850, Linux 6.12) builds `qmi_sensors_v2.c` in
place of the first: `Service::SensorV2` counts the sensors, lists them in
pages of 96 and has integer millidegrees. Look services up with
`Service::version()`. Its `qmi_cooling.c` also takes 64 more coolers. Supply the QRTR instance and thermal policy in the host.

## Operation

Bind one connected packet endpoint per controller. Provide a receive
array of `Service::receive()` bytes, 3190 for sensors (3186 for version two) and 1106 for
cooling (`cooling::MAX_EXTENDED`, 3286, for more than 32 coolers), plus one `Device` per remote entry. Size the lower QRTR and
GLINK buffers for the same payload plus routing headers. A sensor
or cooler inventory can span 96 entries, one of version two any number. Matching is
case-insensitive. Duplicates, short storage and invalid names prevent
publication of a partial inventory.

Temperatures and thresholds are signed millidegrees Celsius. The
driver converts binary32 values using integer arithmetic. A read
waits for both registration success and a current sample, allowing
the indication to arrive first. `Config::LINUX` accepts unnumbered
current reports. Use `unnumbered: false` when firmware echoes sequence
numbers reliably. Without an echo, a concurrent current report for
the same sensor can satisfy a read. Upper and lower trip boundaries
are inclusive. A threshold must round-trip to the same millidegree.

Cooling requests retain the local vote, last reported request and
effective level separately. A query in flight never rolls back a more
recent level indication. Dispatch incoming data with `step`, including
while idle. Use `finish` after a timeout or cancelled wait. Release
trips, subscriptions and votes before clean stop. Consult `checked` for
a live inventory. Both cached access and release verify the transport
boot even when there is no command to send. `execute` checks the lease
before looking up a sensor or applying cached mitigation limits. When
using `begin` directly on a new lease, call `checked` first.

Call `lost` on service withdrawal within a boot. A changed transport
generation also fails the client, even if the peer reused its address.
`pending` identifies the unresolved command. `interruption` distinguishes
queued, sending and published QMI traffic. An acknowledged temperature
request can instead be waiting for a report with `awaiting_sample`.
Treat the old inventory as historical. Save `Device::profile()` before
`disconnect`, drain the old endpoint, discover the new service and
resolve selected profiles by name. Only acknowledged local settings are
saved. Replay only those authorized for the new endpoint.

## Verification

| [T1 properties](tests/control.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Temperature encoding and trip order | Remote monitoring and service loss | Trip windows and level limits |

30 tests include binary32 round trips, both reply orders, stale and
missing data, cancellation, level bounds, cross-client constraints,
replacement notifications, reordered limits, reset and replay. Miri
covered both new lease checks for stale samples and mitigation limits.
Packet removal covers nine TS, eleven TS version two and eleven TMD operations. Real QRTR, GLINK, SMEM and IPCC integration audits
synchronization and removal at 71 sensor and 74 mitigation accesses.
A further 83 service-withdrawal and 116 GLINK-restart boundaries cover
an unanswered threshold or vote, reordered devices and profile recovery.
Six Kani harnesses cover threshold evaluation, report matching, level
checks and release decisions. With `NopHal` and the queue model on
x86-64 the future sizes in bytes are 296 for start, 320 for execute,
256 for finish and 392 for release.

The [WASI example](model/examples/qcom_qmi_thermal_wasm_demo.rs)
exercises both services. Criterion targets are compile-checked.
Physical thermal response, sensor calibration, device-specific level
semantics and timing under firmware load remain unmeasured.

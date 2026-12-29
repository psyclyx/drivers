# halos-qcom-see

Qualcomm Sensor Execution Environment client over an ordered packet
service. It supports the SNS QMI v01 service, direct GLINK sessions and
the direct IPC schema. Firmware owns the sensor buses and publishes
sensor identities, attributes and measurements at runtime.

## Scope and references

The wire format follows Qualcomm's
[SNS client service](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/core/qshQmiIDL/sns_client_api_v01.c),
[client schema](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_client.proto),
[standard messages](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_std.proto),
[standard sensor schema](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_std_sensor.proto),
[SUID lookup](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_suid.proto),
[GLINK](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_client_glink.proto)
and [IPC](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_client_ipc.proto) schemas.
The control flow and waits draw on
[QSH GLINK sessions](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/core/sessionImpl/src/glinkSession.cpp),
[CHRE's QMI client](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/platform/slpi/see/sns_qmi_client.c),
[SEE request handling](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/platform/slpi/see/see_helper.cc)
and [timeout constants](https://android.googlesource.com/platform/system/chre/+/77beed6007208e42009a789eab55df13f9069e0b/platform/slpi/include/chre/platform/slpi/see/see_helper.h).
Linux transport counterparts include `net/qrtr/qrtr.c`,
`drivers/soc/qcom/qmi_encdec.c` and `drivers/rpmsg/qcom_glink_native.c`.
The client uses separate transport drivers through `ipc::Packet`.

## Layout and ownership

- `request` builds one-shot or continuous directory lookups, attribute,
  flush, debug, disable, streaming, on-change, calibration reset and
  physical test requests. Dedicated payloads support
  [event-gated sampling](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_std_event_gated_sensor.proto),
  [hinge angles](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_hinge_angle.proto) and
  [human presence](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_human_presence_detect.proto). Configure suspend delivery, deferred IDs,
  batching, passive participation, permissions, resampling, threshold and
  technology in `Policy`. Caller-defined sensor payloads have an explicit
  subscription effect.
- `wire` frames QMI, direct connect and disconnect, direct commands,
  version queries, acknowledgements and indications. Use
  `wire::service(instance)` on a QRTR router with a dedicated client
  endpoint. Supply at least `REQUEST_BYTES` and `JUMBO_BYTES` for full
  QMI support. Disable jumbo and use `REPORT_BYTES` for smaller links.
  Upstream receive intents, queues and transport headers also need space.
- `Controller` owns borrowed packet buffers and one slot per active
  SUID. All continuous lookups on the directory share a slot. Keep the
  port bound to one peer. Direct sessions require ordered, exactly-once
  responses since they have no transaction number. Use an independent
  port or upstream demultiplexer per controller. GLINK negotiated limits
  conservatively apply to whole datagrams.
- `begin` and `advance` support a poll loop. The async methods use the
  same operations with bounded waits. Replies commit subscriptions only
  on success. Notifications can precede replies. Keep dispatching while
  idle and call `finish` after interrupted waits. Only an unsent request
  can be cancelled locally. Serialize flushes per SUID and wait for an
  explicit marker. After `shutdown`, close the port. After remote reset,
  drain stale packets, call `after_reset`, and discover sensors again.
  A changed transport boot revokes the binding before a pending request or
  flush can use a newly discovered service at the same address.
  On withdrawal call `lost` immediately. A transport fault does this
  automatically. It revokes IDs, flush state and slots. Inspect
  `interrupted()` before reset for the identity of unfinished work.
  Delivery may be uncertain, so avoid replaying a device test or reset.
- For dynamic sensor IDs, supply a `directory::Entry` per requested
  data type with independent storage. Use one `Directory` on a client.
  `register` submits the registrations and collects early results.
  Call it again after interruption to resume the same request.
  `wait` accepts a separate caller deadline for `Until::Lists` or
  `Until::Discovered`. The latter additionally waits for the service's
  one-time discovery marker. An empty list confirms absence. Check
  `Snapshot::truncated` before using the retained IDs. On other commands
  and during idle dispatch, forward events to `Directory::observe`
  for continuous updates. A successful directory disable retires all
  registrations while preserving the session discovery timestamp.
  After a fresh start, explicitly register again and configure streams
  with the newly returned IDs. Keep the controller and directory paired.
- `event` validates every header in a batch before delivery. Choose
  `Schema` using sensor metadata because event IDs overlap. Standard
  samples preserve binary32 bits and offer integer conversion. Supply
  the timer frequency and epoch relationship for timestamp translation.
  Sensor-specific decoders include physical configuration, calibration,
  self-test, proximity, SAR, hall, motion, orientation, step count, presence
  and device modes, plus
  [device context](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_device_context.proto). `attribute` provides lazy traversal of nested tuples.
  Applications choose acceptable payloads and bound traversal depth.

## Direct reports

The separate [direct channel schema](https://github.com/qualcomm/sensinghub/blob/32d44975332769f62cd6ce068a4a3add66f324e3/apis/proto/sns_direct_channel.proto)
defines channel creation, timestamp offsets, stream configuration and
removal. `direct` implements those payloads and the little-endian
[Android sensor record](https://developer.android.com/reference/android/hardware/SensorDirectChannel)
format. This service is distinct from direct GLINK packet delivery.

1. Allocate dedicated shared memory. Supply its descriptor and byte
   count in `direct::Buffer`. Use `Channel::new` to validate and clear
   the mapping before making it visible to the DSP. Register the exact
   allocation in the authorized process and retain it for the lease.
2. Call `prepare` to obtain a method, payload and ticket. Submit the
   payload through the platform's approved direct service binding.
   Mark the invocation with `submit` before the transport can publish
   it. Retain the ticket together with the RPC job. Use `complete`
   after a correlated, definitive response. Only an invocation that
   has never reached the transport can be cancelled locally.
3. Create a channel, optionally set a signed offset in sensor ticks
   and set one or more streams. The key includes calibration and
   resampling preferences. The standard nested request retains
   batching, passive mode and allowed technologies. Other client
   policy fields are rejected. A generic channel accepts one stream.
   `Latency` decodes its performance messages.
4. For a structured channel, supply a unique positive report handle
   and sensor type per stream. Use `read` with the original mapping,
   for example a `qcom_fastrpc::Controller::descriptor` borrow. Keep
   ordinals separate from physical slots. A sequence wraps from
   0xffffffff to one, while records wrap at the last complete 104-byte
   slot. Tail bytes are ignored. After overrun the reader finds the
   oldest surviving event by binary search and reports the gap.
   Read at least once in each half of the counter range.
5. Use coherent memory with indivisible aligned 32-bit counter reads.
   A changed publication word during a copy yields `Read::Retry`.
   The producer must publish the complete record before its counter.
   If it overwrites a live slot before invalidating the old counter,
   exclude simultaneous access to that slot for strict consistency.
6. Remove streams, drain old reports before reusing tokens and delete
   the empty channel before unmapping. An interrupted wait preserves
   ownership. After link loss use `lost` and retain storage until
   peer reset, quiescence and `after_reset`.

For [FastRPC service restart](../../platform/qcom-fastrpc/README.md#static-service-restart),
register a monitored sensor session. Quarantine the direct channel with
`lost` when the service goes down. After isolating the old process, retire
its FastRPC jobs and mappings, then call `Channel::after_reset`. For a
replacement channel, clear the same allocation with `Channel::new`
through an `idle_descriptor` loan. Reattach and map the descriptor only
when the sensor service is ready. Other processes can remain online.

## Verification

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Report ordering and rate conversion | Service discovery and recovery | Directory and message sizes |

All 50 tests passed natively. Miri checks include direct report publication,
process restart and the mapped DMA path, with four cases per property.
Tests include a full request and direct multi-event
indication checked against protoc 36.2 with public QSH schemas, generated
wire properties, delivery races, negative replies, malformed inputs,
capacity, reset and transport loss. The integration audit exercises a
real QRTR client over GLINK, SMEM and IPCC. It checks DMA and fence traces
and removes the link at every one of 67 MMIO access points. Dynamic
rediscovery during flush sweeps all 95 service and 97 processor restart
boundaries while the GLINK edge stays online. A GLINK reboot with reused
QRTR addresses sweeps 115 more boundaries. A second
audit binds synthetic service methods on a real
FastRPC sensors process backed by GLINK, SMEM and IPCC. It creates,
configures, reads, removes and deletes a direct stream, sweeping all 78
MMIO boundaries. Repeating after a protection-domain reset sweeps 93
MMIO boundaries. The producer resolves the descriptor address from the
FastRPC process mapping. A [translated service test](tests/direct_rpc.rs)
runs the same exchange through two 8 KiB loans backed by SMMUv2 v500,
one for RPC metadata and one for sensor reports. It checks the tagged
bank and the DMA order of the 40th record, which crosses a page, both
before and after process restart. It then verifies that both ends of
each mapping fault after teardown.
A direct DMA trace checks publication, both counter
reads around the record copy and lease retirement across delete and
reset, including a late loss notification. Independent protoc vectors
cover each direct message.
Twelve Kani harnesses cover rate classification, service instances, array lengths,
message ranges, directory effects and extents, retention, error precedence and
clock conversion, direct counter rollover, record bounds and overrun recovery.

On the x86-64 debug test build with `NopHal` and the packet model, Send
future sizes in bytes are 296 for `start`, 296 for `version`, 424 for
`execute`, 528 for `flush`, 512 for `shutdown`, 416 for directory registration
and 344 for the directory wait. The WASI model
example discovers a synthetic sensor and checks packet and direct reports.
The framing and decoding benchmark compiles. No timings were collected.

## Limits

No physical hardware has been verified. The client does not load
firmware, implement the sensor algorithms, authorize tests or calibrations,
or select firmware-specific remote handles and method numbers. These
and the generic channel memory layout are absent from the published
protobuf schema. The caller supplies that binding. Caller policy
chooses which commands are appropriate. Unknown vendor event payloads
remain available as bytes. The host supplies scheduling, subsystem restart
detection and application-level time synchronization.

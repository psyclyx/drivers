# halos-qcom-modem

QMI service clients for an integrated Qualcomm modem. This crate covers
management, network selection, card access, configuration, calls, messaging,
phonebooks and IMS. It uses the allocation-free packet and radio clients
in `ipc` and the wire definitions in `qmi`. It contains no network selection
policy, card data, carrier configuration or modem firmware.

## Interfaces

Each row uses a separate service port. The type of the device restricts
the commands accepted on that port. All eleven service paths run over the
production QRTR, GLINK, SMEM and IPCC drivers in the integration tests.

| Device | Service and wire reference | What the client tracks |
| --- | --- | --- |
| `Management` | [DMS](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-dms.json) | Operating mode, interface capabilities, power, card and provisioning state |
| `Network` | [NAS](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-nas.json) | Serving system, signal, radio and subscription status, registration, scans and aborts |
| `Cards` | [UIM](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-uim.json) | Physical and logical slots, applications, channels, refresh, file access, PIN status, authentication and APDUs |
| `Configs` | [PDC](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-pdc.json) | Configuration inventory, transfer, selection, activation, refresh and capacity |
| `Calls` | [VOICE](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-voice.json) | Call inventory, per-call actions, tones, supplementary services, USSD, codec, media and handover |
| `Messages<N>` | [WMS](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-wms.json) | Delivery receipts, message store, outgoing references and failure reports, cell broadcast and transport |
| `Phonebook<N>` | [PBM](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-pbm.json) | Directory capacity and state, counted reads, changes, labels, groups and service-number sources |
| `Ims` | [IMS](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-ims.json) | Subscription, service settings, policy priorities and additional settings errors |
| `Registration` | [IMSA](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-imsa.json) | Registration, availability and access technology |
| `Presence` | [IMSP](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-imsp.json) | Presence enabler state |
| `Contexts<N>` | [IMSDCM](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-imsdcm.json) | Two-phase activation and release of instance-scoped packet contexts |

Additional records follow the public
[Gobi message structures](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/gobi-api/GobiAPI_2013-07-31-1347/GobiConnectionMgmt/GobiConnectionMgmtAPIStructs.h)
and [enumerations](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/gobi-api/GobiAPI_2013-07-31-1347/GobiConnectionMgmt/GobiConnectionMgmtAPIEnums.h). The Linux
[QMI transaction code](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qmi_interface.c)
and [QRTR endpoint code](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/net/qrtr/qrtr.c) describe the lower
transport. `Timeouts::LINUX` uses the ordinary ten-second and scan
five-minute waits in [qmicli-nas.c](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/src/qmicli/qmicli-nas.c)
and [qmicli-uim.c](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/src/qmicli/qmicli-uim.c). The one-millisecond
poll cadence is a configurable host choice.

## Integration

1. Authorize and discover the remote service. Use `address::<D>` with
   the service version and instance offered by the modem. Bind a separate
   `ipc::Packet` endpoint for each live client.
2. Construct `Controller::new` with a device, TX and RX buffers and
   deadlines. Size RX for the largest response **and** asynchronous
   event. An undersized packet receiver may leave the packet queued.
   Serialize each controller and run independent clients concurrently.
3. Use `execute` for a bounded typed transaction. The result distinguishes
   a transport or protocol error from a modem refusal. Inspect
   `Reply::Rejected` for diagnostic fields or use `accepted` to return
   a device error. A positive direct response can still require an
   indication or a service-specific result check.
4. For event loops, use `begin`, `step` and `complete`. While idle,
   continue servicing `step` for incoming traffic. Callbacks borrow the
   current packet only. Process every notification, including ones
   received before the matching command response. Copy only what the
   caller needs to retain.
5. A timeout or a dropped future preserves the outstanding command.
   Resume with `finish` and the original method. Only unpublished
   commands can be cancelled with `cancel_unsent`. Side operations
   such as a refresh vote or delivery receipt have their own transaction
   number. Finish the primary and use `drain` for pending side responses
   and deferred results. No published command is retransmitted.
6. Release owned resources and call `stop`. On modem restart, call
   `lost` and then `rebind` on a fresh service port. A contradictory
   acknowledgement or undecodable matched response can leave the
   service `Uncertain`. Quiesce the old peer and reconcile any external
   effects before reusing a binding.

### Service replacement

On a new lease, use `Controller::checked` before reading cached state,
calling `begin` or consuming a response with `complete`. The check binds
or verifies `Packet::generation` without reading a packet. Both `step`
and `finish` check retained replies. An empty `drain` and a completed
upload also verify the lease. A boot change clears stale power status,
reassembled APDUs and upload state. A UIM refresh vote checks for such
a change even with a saved reply or an outstanding vote. On mismatch
it preserves both publication phases and clears the caller's scratch
buffer. Call `lost` on service withdrawal within a boot, or on reset when
the transport omits generation support.

A QRTR server departure revokes just that service. A processor departure
revokes all of its services. Treat a renewed advertisement at the same
address as a fresh connection. A transport error or changed boot identity calls `lost` directly.
This applies before both primary and auxiliary operations.
Inspect `interruption()` before `rebind` for the primary and side request
headers and their publication phases. A received acknowledgement may
still require an indication. `deferred()` retains the request header
until the completion arrives or the failed endpoint is rebound.
Packet contents and service-local handles are cleared on disconnect.

After rebind, resubmit the caller's choice of subscriptions and event
filters. Refresh network status, active calls, card inventory and other
observations from the new service. The service state does not authorize
repeating a mutation. Reconcile pending deliveries, configuration
uploads and acknowledged commands separately. A confirmed modem-side
effect can outlive a host connection.

### Ownership and event ordering

- The caller authorizes every transmission, card operation and persistent
  change. Do not automatically retry credentials, PINs, sends or uploads.
  Clear borrowed reply buffers with `clear` after processing. Successful
  sends clear TX. Notices clear RX after the callback. `lost`, `stop`
  and `into_buffers` clear packet storage. The embedding protects all
  other copies, including callback output and any transport queues.
- NAS registration and packet attachment are observations. A command
  acknowledgement alone cannot establish service. Direct scan aborts
  have an independent reply. An incremental scan needs a terminal status.
  Bind and activate WDS sessions separately through `qcom-wds`, then use
  the corresponding RMNET mux. Positioning uses `qcom-loc`.
- Card selectors use one-based slots. UIM application selectors use
  modem-provided positions. A card removal or disruptive refresh invalidates
  dependent commands and ownership. `Cards::with_apdu` borrows a response
  buffer plus one coverage bit per byte. Out-of-order fragments and
  identical overlaps are safe. Conflicting overlaps discard the response.
  Include two trailing card status bytes in the allocation. With no space
  for an announced size, `Reception::Streaming` hands reassembly and its
  lifetime to the embedding. Use `clear_apdu` before releasing a completed
  response. Close all logical channels explicitly.
- For ISO 7816 APDUs, use `begin_apdu` with a short or extended
  `iso7816::Command`. The supplied scratch prefix is cleared after
  encoding. `finish_apdu` keeps the QMI status distinct from the
  card's SW1 and SW2, including the response descriptor that can
  arrive with an insufficient-resources error. Follow `Delivery::Long`
  with `drain` and `long_apdu` when reassembly storage is available.
  The driver never resends a delivered command or automatically
  issues card follow-ups. Use `clear` and `clear_apdu` after use.
- Supply a distinct token for each deferred request whenever supported.
  A service omitting a token can only correlate one outstanding operation
  of that type. `Configs::upload` checks each segment's acknowledgement
  and the reported byte counts. Resume with the original `Upload` and
  image on the same connection. A reset invalidates the cursor.
  Uploading does not select or activate a configuration.
- Call ownership remains with the modem. A client releases active tones
  and interactive sessions before detaching. Receiving an incoming call
  cannot answer or end it. The host coordinates audio routing and call
  policy. Codec and access changes reach the event callback.
- WMS delivers complete encoded PDUs. `Ticket::reply` preserves the
  delivery transaction, protocol and IMS choice. The default queue
  holds eight receipts. On `Delivery::Full`, retain the ticket and use
  `admit` once space is available. Keep it with its original controller.
  Check retained tickets with `Messages::reply` before encoding an ACK.
  Both operations reject tickets from a previous service binding. Raw
  acknowledgement records lack a binding ID and apply only to the live
  service. A modem rejection or network failure
  leaves the ticket live. The owner supplies the delivery decision, any
  error cause and all retry policy.
- PBM uses the byte-length UCS-2 record profile. Each read covers an
  inclusive interval of up to `8*N` positions, 1,024 by default. The
  client checks the announced count, packet sequence, record bounds,
  duplicates and references from supplementary fields. Rows are
  provisional until `Progress::result` succeeds. Discard a snapshot
  invalidated by a conflicting change, initialization or refresh.
- IMS policy, registration, presence and packet contexts are different
  services. A settings-specific error leaves cached priorities unchanged.
  Treat early data context notifications as provisional until the direct
  activation response agrees. Retain the supplied address if needed and
  close the confirmed context using its exact identifier and instance.
  The default table holds eight contexts.

## Verification and limits

| [T1 properties](tests/) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Identifiers and fragmented APDUs | Call, message and SIM transactions | Call state, upload progress and receipt ownership |

Miri covered the original 99 tests with four property cases and six
additional lease changes in a focused run. The scoped gate covers
105 native tests, no-std and WebAssembly builds,
documentation and twelve Kani proofs. The proofs check byte membership,
deferred identity, radio and PLMN handling, call-state admission, APDU
coverage and command envelope lengths, upload bounds, receipt ownership, phonebook extents and IMS
context correlation. Native tests include randomized protocol cases,
early, duplicate, conflicting and missing results, cancellation,
malformed fields and recovery.

The packet removal sweep covers all ten accesses of a UIM inventory,
channel, APDU and close sequence. The integration fixture audits DMA
synchronization and barriers and injects removal at every MMIO boundary.
Ten service cases each exercise 62 accesses. IMS context activation,
indication and release exercise 67. Replacing a node during a WMS receipt
and reusing receipt numbers on a fresh port exercises 85. Rebooting the same GLINK edge with identical router
addresses and a retained WMS receipt exercises 103. The synthetic peers support typed
operations with injectable storage, state, event ordering and faults.
The models do not emulate a SIM filesystem, radio environment, network
operator, authentication algorithms or full IMS backend.

Native debug Send futures measure 296 bytes for serving-system and
card queries and `finish_apdu`, 256 for `finish`, 288 for `drain` and 376 for segmented
upload. The `qcom_modem_wasm_demo` example answers and releases one
synthetic call. The Criterion target covers call inventory dispatch.
No live modem, network or card was exercised.

The driver targets the exposed QMI profiles. A peer may omit operations
or optional fields. Extended and vendor-specific PBM formats, eSIM
profile management, SMS coding, supplementary-service policy, media
processing, emergency routing, certificate provisioning and a complete
telephony framework remain outside this crate.

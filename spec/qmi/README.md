# halos-qmi

QMI service datagrams carried by QRTR. The
[QMI header](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/include/linux/soc/qcom/qmi.h),
[codec](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qmi_encdec.c)
and [interface](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/qmi_interface.c)
define the packed seven-byte envelope, transaction matching and
little-endian TLV fields.

`Builder` writes into caller storage and returns the datagram length.
Reserve a value for a nested structure, then fill the zeroed bytes in
the order the service defines. `Message::parse` validates all TLV bounds.
Use `validate` for singleton schemas. It checks required fields and
rejects unknown mandatory tags while permitting optional extensions.
Use `tlvs` for schemas that allow repeats. Check `header.matches`,
the sender address and the common result before consuming reply data.

The transport owns peer discovery and lifetime. Callers own outstanding
requests and handle late replies. `Transactions` provides a cycling
counter for serialized exchanges. Zero is accepted on input. Service
field layouts live in individual modules. QRTR discovery and modem
control multiplexing stay outside the codecs.

## Remote storage

`rmtfs` implements remote storage v01 from the [service schema](https://github.com/linux-msm/rmtfs/blob/b30a3eb38f9af283f18dbd3c7755653efc52c094/qmi_rmtfs.qmi) and [element tables](https://github.com/linux-msm/rmtfs/blob/b30a3eb38f9af283f18dbd3c7755653efc52c094/qmi_rmtfs.c).
It borrows opaque identifiers, validates counted sector vectors and
preserves the 64-bit allocated address and 32-bit transfer addresses.
The driver limits each request to authorized storage and shared memory.

## Radio service codecs

[Device management and WLAN firmware definitions](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/net/wireless/cnss_utils)
and [ath10k](https://github.com/torvalds/linux/tree/master/drivers/net/wireless/ath/ath10k)
define the additional service schemas. `dms` encodes and decodes
GET_MAC_ADDRESS for WLAN and Bluetooth. `wlfw` implements the integrated
WLAN v01 profile, including indication registration, host capabilities,
MSA sharing, identity, calibration, board file segments, CE routing,
power and restart indications. `ConfigView` borrows validated packed
tables. `Configuration` encodes caller-provided slices. The service
codecs use `ServiceError` for message and value checks and preserve
the underlying `Error` for wire failures.

Applications check memory permissions, DMA bounds, file sequencing and
service lifetime. Diagnostic memory access, tracing, MHI allocations,
MLO control and WLAN calling commands are outside this profile.

## Modem and card management

`dms::modem` covers [device management](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-dms.json), including operating mode,
power, clocks, radio capabilities, identity and asynchronous device
reports. `uim` covers [card access](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-uim.json) and physical slot maps,
applications and provisioning, transparent and record files, APDUs,
logical channels, card refresh, subscription and PIN operations.
The combined application indices and little-endian directory numbers
follow [qmicli-uim.c](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/src/qmicli/qmicli-uim.c).
Treat identifiers, subscriber data, APDUs and card credentials as
private. No PIN retries or code selection happen in these codecs.
The owner supplies any credential used in an authorized card command.
Factory provisioning and remote SIM lock management are outside this
profile.

`uim::extended` handles deferred card results, authenticated card
challenge exchanges, card service status, refresh voting and answer to
reset. A long APDU can begin with a failed service response. Decode
`Failure::detail::<uim::channel::Response>` to retrieve its size and
correlation token, then validate each `ApduPart` against that descriptor.

## Network access and telephony

[Network access](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-nas.json) covers network scans,
incremental results, registration, selection preferences, band masks,
cell location, operator names, serving systems, signal measurements
standby roles, subscription binding, IMS registration preferences,
LTE broadcast time and access-specific system information. Responses and indications can
place equivalent fields at different tags.

[Voice](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-voice.json) covers call control, supplementary services, USSD and DTMF.
[Wireless messaging](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-wms.json) handles event reports, service center
settings, routing, storage, acknowledgements and PDU transfer.
The codecs borrow numbers, names, message contents and notifications.
Callers supply all user choices, text conversion and transport PDUs.
`voice::extended` adds IP media controls, identity and forwarding
queries, speech codec, handover and conference events.
`wms::extended` covers service readiness, routing preferences, center
addresses, memory availability and token-bearing transmission events.

The IMS services cover [settings](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-ims.json), [registration](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-imsa.json),
[presence](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-imsp.json) and [data contexts](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-imsdcm.json). The
[configuration](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-pdc.json) service transfers caller-owned profiles
and tracks completion by token. [Phonebook management](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-pbm.json)
includes record capacities, emergency directories and byte-counted
PBM record reads, edits, searches, labels and change notifications.
The legacy record dialect counts UCS-2 bytes. Callers handle text
conversion. Treat subscription, call, message and location data as private.

The additional NAS, UIM, PBM, PDC, voice and messaging layouts follow the
[Gobi message definitions](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/gobi-api/GobiAPI_2013-07-31-1347/GobiConnectionMgmt/GobiConnectionMgmtAPIStructs.h)
and [command identifiers](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/gobi-api/GobiAPI_2013-07-31-1347/GobiConnectionMgmt/GobiConnectionMgmtAPIEnums.h).
The codecs expose caller-selected operations, including changes that
can affect service or persistent card data. Subscriber authorization,
storage, network policy and routing of calls and messages belong to
the system using the modem.

## Positioning

`loc` implements QMI LOC v2, using the [interface](https://android.googlesource.com/device/google/marlin/+/2c6bcddf4e837b61a0111b5aaf175787c90fec16/location/loc_api/loc_api_v02/location_service_v02.h),
[wire layouts](https://android.googlesource.com/device/google/marlin/+/2c6bcddf4e837b61a0111b5aaf175787c90fec16/location/loc_api/loc_api_v02/location_service_v02.c)
and [libqmi service description](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-loc.json).
`Done(method)` selects a deferred service completion. A successful
ordinary response acknowledges receipt. Inspect the subsequent
indication status and any part number or payload token before
continuing. Position fixes use raw binary64 coordinates, and most
other measured values use raw binary32.

The service includes fix sessions, satellite and NMEA reports, raw
observations, orbit coefficients, network verification, assistance,
time and inertial data, batch collection, distance reporting and
circular regions. Two layouts for event 0x2c have separate descriptors.
The v02 session event requires tag 1. The recurrence-only variant
uses a four-byte tag 0x10. Receiver limits depend on the firmware.
The codec bounds each wire count by its representation. Callers apply
the service revision's tighter table limits and supply any assistance
payloads. Location permissions and responses to network verification
remain with the host.

## Packet data sessions

The [WDS](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-wds.json), [QoS](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-qos.json) and [DSD](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-dsd.json) wire descriptions supply message
identifiers, field widths and tag assignments. The typed `radio::Method`
and `radio::Notice` descriptors operate on any caller-provided byte
storage. A negative response retains its service-specific payload.
Variable-length data, including profile names and DNS search lists,
borrows the original packet. `Octets` includes the nested length.
Unprefixed strings consume the rest of a field.

`wds` covers session start, stop, cancellation, subscription, port
binding, call end reasons, dormancy, activation profiles, LTE attach
lists, bearer events, connection state, per-family IP settings and
statistics. `qos` covers MAP binding, subscription, flow status and
network support. `dsd` covers access point roles and system selection
reports. Proprietary USB modem management extensions are outside the
service codecs. Callers own subscriber policy, secret storage and
transaction lifetime.

## Subsystem control

`ssctl` implements subsystem control v2 messages for peer lifecycle
events, shutdown requests, shutdown-ready indications and counted
failure reasons. The references are [sysmon-qmi.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/sysmon-qmi.c)
and [sysmon.h](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/include/soc/qcom/sysmon.h). The host
waits for shutdown readiness independently of the ordinary response.
`drivers/remoteproc/qcom_sysmon.c` of the OnePlus SM8850 tree (Linux 6.12)
adds the event with a count of stops, `SUBSYS_EVENT_COUNTED`.

## Service discovery and ADSP voting

`servreg::locator` implements the [domain registry](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/service-locator-private.h).
It borrows packed lists of up to 32 services or domains. Top-level
names are raw strings and nested names include a length byte.
`servreg::notify` covers [registration and state updates](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/service-notifier-private.h),
queries, notification acknowledgements and protection domain restarts.
The acknowledgement returns the update's nested transaction number.
`pgs` covers [ADSP manual power votes](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/adsp_lpm_voting_v01.c).

## CoreSight

`coresight` encodes the [remote ETM control request](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-qmi.h)
used by [the remote trace source](https://github.com/LineageOS/android_kernel_oneplus_sm4350/blob/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/hwtracing/coresight/coresight-remote-etm.c).
It checks the 32-bit state enum, required tag and status reply. The
remote processor is selected by service instance.

## SLIMbus

`slimbus` covers the satellite resource service from
[slim-msm.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/slimbus/slim-msm.c).
It encodes hardware instance and role selection, power votes, framer
checks and deferred status. A deferred vote needs two successful replies,
one for the original power transaction and one for the status query.

## Thermal services

`thermal` implements version one of the
[thermal sensor service](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/thermal_sensor_service_v01.c) and
[thermal mitigation service](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/thermal/qcom/thermal_mitigation_device_service_v01.c).
Enumeration validates all nested names and the optional sensor
extension list before providing an iterator. The TS codec preserves
binary32 bits and sequence numbers. TMD covers setting, querying,
subscribing and reporting mitigation levels. For the OnePlus 15,
`Service::SensorV2` has version two of the sensor service
(`thermal_sensor_service_v02.c` of its SM8850 tree) and the cooling list
its extension of 64 more devices.

## Dynamic heap sharing

`memshare` covers [generic allocation, release and capacity messages](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/drivers/soc/qcom/memshare/heap_mem_ext_v01.c).
Each address entry is 12 bytes on the wire. The array is counted in
one octet, with at most 64 entries. The host validates ownership and
the exact region before changing VM access permissions.

`packed::Array` provides zero-copy native and wire views of counted
fixed-width records. It validates every record before exposing an entry.
The count occupies one byte up to 255 entries, then two bytes.

`ipa` implements the embedded IP Accelerator services on the application
processor and modem. It covers initial memory assignment and readiness,
indication registration, power and aggregation parameters, forced data
path clearance, endpoint descriptions, filters, connection offload,
uplink firewall, quota and statistics. Filter equations occupy 150 bytes
without C padding. The service preserves raw family and action values for
the caller's selected ABI. MHI channel allocation and external PCIe modem
management remain outside this codec. See [ipa_qmi_msg.c](https://github.com/torvalds/linux/blob/97d73c8251226cf27cc6656b4c542869bb8c69fa/drivers/net/ipa/ipa_qmi_msg.c)
and [ipa_qmi_service_v01.c](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/dataipa/drivers/platform/msm/ipa/ipa_v3/ipa_qmi_service_v01.c).

## Data ports and flow control

`data::Endpoint` represents the physical link separately from its logical
MAP multiplexers. `dpm` opens named and hardware-backed ports and closes
the client session. `wda` negotiates the data format, tests loopback and
exchanges Ethernet settings and power-save commands. `dfc` binds to a
port, subscribes to updates, queries grants and receives bearer flow and
link reports. The in-band MAP commands live in `halos-qmap`.

These layouts follow the [Data Port Mapper](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-dpm.json)
and [Wireless Data Administrative schema](https://github.com/linux-mobile-broadband/libqmi/blob/1cad48593c8335b9b18992f97bf5320b110a112a/data/qmi-service-wda.json)
in libqmi, plus the kernel [power-save](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/wda_qmi.c)
and [flow-control](https://github.com/LineageOS/android_kernel_oneplus_sm4350/tree/98a38783f42f5588bf00cd933e299aedc589bc10/techpack/datarmnet/core/dfc_qmi.c) clients.

`packed::Sequence` supports nested variable-width lists. Decoding checks
all record extents before yielding the first. Encoding native records
measures their size before reserving an exact TLV. A decoded list can be
forwarded directly from its original bytes without materializing the rows.

## Verification

183 tests and a typed request example cover framing, service commands
and events. They include byte vectors, malformed lengths, repeated
fields, maximum messages, host capability quirks and property checks.
The service suites include 16 tests on network access, 11 on voice and
messaging, 10 on IMS, configuration and phonebook formats, 15 on additional
card, phonebook, configuration and telephony formats, and 14 on location
services. Location tests check the maximum v02 packet lengths for
positions, satellite and verification reports, orbit parts, raw
observations, polynomial data, external samples and batches.

65 Kani harnesses cover header bounds, reply matching, transaction
rollover, failed appends and individual services. They check nested
lengths, tag identities, packed record fields, address arithmetic,
integer widths, status codes, bit masks and bounded subscriber data.
The codecs use no I/O. Hardware and radio firmware execution were
not tested.

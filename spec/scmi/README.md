# halos-scmi

Messages of the Arm System Control and Management Interface (DEN0056), as
far as the OnePlus 15 needs them: the message header, the shared memory
channel, the base protocol (0x10), the performance protocol (0x13) with
its events, and fast channels with their doorbells. No I/O and no state.
The transport and the vendor protocols belong to the driver, here
`halos-qcom-cpucp`. `Firmware` is the port between that driver and one that
needs an algorithm of the firmware, such as `halos-coresight-uetm`.

A decoder takes the words of a reply and returns `None` when the reply is
too short. A refused command decodes to a `Refusal` that names the status
of the standard. A domain with level indexes and one with plain levels
convert to a frequency with `Domain::hz`, which saturates.

## Sources

| Part | File |
| --- | --- |
| Header, status codes | `drivers/firmware/arm_scmi/common.h`, `protocols.h` |
| Shared memory | `drivers/firmware/arm_scmi/shmem.c` |
| Base protocol | `drivers/firmware/arm_scmi/base.c` |
| Performance protocol, events | `drivers/firmware/arm_scmi/perf.c` |
| Fast channels | `drivers/firmware/arm_scmi/driver.c`, `scmi_common_fastchannel_init` |
| Vendor port | OnePlus `include/linux/qcom_scmi_vendor.h` |

Mainline 7.4-rc2 and the OnePlus kernel for the SM8850 (6.12).

## Verification

Ten native tests, one of them a property over arbitrary replies. Seven Kani
harnesses: header packing, status, message lengths, bounds of a level list,
frequency overflow and the preserved bits of a doorbell.

## Known gaps

- Clock (0x14), power, sensor, reset, voltage, power capping and pin
  control protocols are left out. The phone has a clock protocol node, but
  nothing in its device tree uses it.
- Statistics memory of the performance protocol is not decoded.

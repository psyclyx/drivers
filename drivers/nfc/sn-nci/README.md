# halos-sn-nci

NXP SN1xx, SN220 and SN300 NFC controllers over I²C, and the power, cold
reset and reset protection of the embedded secure element in the package.
Model-only. No on-device validation.

## Scope and sources

A new crate beside `st21nfc`, because the programming model differs. ST
prefixes idle bytes and resets through a line. NXP gates each read on
data-ready, resets by cycling VEN, keeps a second download protocol and
shares VEN with the secure element. Both use the `nci` crate for framing.

Facts come from the vendor kernel module for SM8850,
`nxp/opensource/driver/nfc/`.

| Part | Source |
| --- | --- |
| VEN levels and delays, download toggle, secure zone | `common.c` `nfc_ioctl_power_states`, `gpio_set_ven`, `nfc_dynamic_protection_ioctl` |
| Reads, writes, retries | `i2c_drv.c` `i2c_read`, `i2c_write` |
| Versions and firmware state | `common_nxp.c` `nfcc_hw_check`, `get_nfcc_chip_type_dl`, `get_nfcc_session_state_dl` |
| Cold reset and protection | `ese_cold_reset.c` `ese_cold_reset_ioctl` |

The OnePlus 15 node `nq@28` uses address 0x28, interrupt GPIO 75, VEN
GPIO 34 and clock request GPIO 35 on an SN220. It has no download line
and no SPI node for the element.

## Integration

1. Configure the VEN output and the data-ready input. Keep the supply
   and the clock request wiring as firmware left them. The board file
   lists no switchable supply for this package.
2. Build `Config::new(Pins { .. })`. SN1xx needs the `download` line.
3. `power_on`, then `identify` once per boot. `Firmware::Torn` and
   `Firmware::Download` mean the update tool must run before `start`.
4. `start` resets NCI, keeping its stored settings, and returns the
   limits for the NCI stack. `send`, `receive` and `command` then move
   packets. The stack keeps credits and matches notifications.
5. Mask the data-ready interrupt in the handler. Call `receive` from the
   worker until it returns none, then unmask.
6. `element_on` and `element_off` keep VEN up for the element.
   `element_reset` and `element_protect` go through the NFC controller.
7. For the secure zone, call `power_off` and `enter_secure`, then hand the
   bus and the lines over. `leave_secure` takes them back.

After an error or a dropped future check `must_reset`. If set, call
`reset` and `start`. A sleeping chip ignores its address once. Commands
repeat by themselves, `send` returns `NoAck` with `must_reset` clear.

## Differences from the vendor driver

- `power_off` leaves VEN up while the element is in use. The vendor
  driver drops it and cuts the element off. `reset` and `download` are
  refused in that case.
- The protection record changes only when the chip agrees. The vendor
  driver flips it on any answer.
- `enter_secure` refuses while either user is active. The vendor driver
  waits up to a second for the element session. The caller can wait.
- An unknown chip is an error. The vendor driver loads anyway.

## Verification

| T1 properties | T2 model tests | T3 Kani proofs |
| --- | --- | --- |
| Arbitrary input, VEN against both users | [tests](tests/) | [proofs](src/proofs.rs) |

21 tests and four Kani harnesses. The model tests cover all three
families, torn firmware, standby, refusals, element and secure zone rules.
Cancellation is tried after every transfer of a command and at every
millisecond of the bring-up. Over the GENI I²C controller 187 register
accesses are audited, with removal after each.

Debug x86-64 futures over GENI take 1,552 bytes for `identify`, 1,600 for
`start`, 1,296 for `send`, 1,104 for `receive`, 1,560 for `command` and
1,592 for `element_protect`. Power operations need at most 168. The
controller has 136.


Criterion builds the version decoder. The WASI example is
`sn_nci_wasm_demo`.

## Known gaps

- Firmware download framing, signature data and the NXP proprietary
  configuration live in the closed userspace HAL. Only raw frames and
  the two queries of the kernel module are here.
- SN110 firmware that answers GET_VERSION with 12 bytes is not decoded.
- No managed credit session like `st21nfc::Session`.
- The query of the secure zone state (TrustZone property 0x506) belongs
  to the platform.
- The vendor's SPI, I3C and UWB variants are absent. The phone has none.

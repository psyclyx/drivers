# halos-i2c-acpm

Speedy PMIC access over a four-word ACPM firmware service. The endpoint
implements `ipc::Rpc<4>` and may be borrowed from `halos-gs-acpm`. The
Speedy channel selects a peripheral bus independently of the mailbox
channel. Each virtual I²C address selects a four-bit bank, including zero.

## Coverage and integration

Based on LineageOS `android_kernel_google_gs-6.1_google-modules`,
`soc/gs/drivers/soc/google/acpm/acpm_mfd.c`,
`soc/gs/include/soc/google/acpm_mfd.h` and
`soc/gs/drivers/i2c/busses/i2c-acpm.c`.

Supports indexed reads, writes and masked writes. `I2c::write_masked8`
sends one update command to firmware. Use these virtual addresses only
with a PMIC adapter. Arbitrary I²C message sequences are unsupported.
Bulk requests split at eight data bytes and reject register wrap before
the first command. A failure partway through a transfer can leave the
first chunks committed. Reconcile state before repeating an operation.

## Verification

| [T1 properties](tests/adapter.rs) | [T2 model tests](tests/) | [T3 Kani proofs](src/proofs.rs) |
| --- | --- | --- |
| Speedy frame packing and page limits | Firmware service and virtual PMIC banks | Channel routing and byte order |

The Speedy service can run directly or behind the ACPM firmware model
and forwards commands to independent target buses. Tests check page
ends, short final chunks, two peripherals at the same bank, forwarding
through SMBus emulation, error mapping and removal. Kani checks routing,
page bounds and byte order. The WASI example sends a masked update
through the mailbox to a virtual PMIC bank.

[Control futures](tests/adapter.rs) over a four-word ACPM channel
are `Send` with `NopHal` and `Sync` register windows. The x86-64 debug
sizes, including the firmware request, are 504 bytes for `read`, 472 for
`write` and 400 for `update`.

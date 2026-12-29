# halos-ra9530

## Scope

Renesas [RA9530](https://www.renesas.com/en/products/ra9530) wireless
receiver and reverse transmitter. Follows `p9221_chip.c`,
`p9221_charger.c` and `p9221_charger.h` from
[LineageOS Google BMS](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/tree/25a95e4a29816368c4877c42d7c6865a75236164/.bms).
The caller supplies the address, power envelope, transmit limits and
coil calibration. The driver verifies ID 0x9530 before enabling interrupts.

## Layout

`wire` covers half-watt units, versioned calibration, role-dependent
events and Qi 1.2.4 §5.2.2.4.1 packet lengths. `ctrl` transfers 16-bit
addresses most-significant byte first, with little-endian data words.
It checks FOD readback, programs current, voltage, capacitors and
overvoltage thresholds, negotiates extended and proprietary power and
handles WattShare transitions. `channel` transfers the two 1 KiB
windows in 32-byte chunks. The type and length fields are committed
after the data. An oversized receive length fails before a payload read.

Poll or service interrupts in worker context. Drain messages before
acknowledging their event bits. On a fault, isolate the charging path
and stop the converter. Reapply receiver settings after a mode change.
Supply separate coil coefficients for each operating profile.

`alignment::Tracker` accepts one host-approved transmitter ID and a
coil calibration. For Dream alignment, poll every 100 ms. The driver
checks EPP output, manufacturer and peer on both sides of the frequency
and current read. A zero manufacturer allows 30 discovery attempts.
Pass the effective frequency trim in hertz. Discard the tracker on
disconnect, role change or policy withdrawal. There is no power change
associated with this indication. A failed or cancelled transfer drops
prior filter state. It cannot contribute a zero-current sample.

`supply::Supply` borrows a calibrated extended or proprietary receiver
as a `charger::Source`. Its budget combines the current peer grant,
overvoltage and thermal limits. The fixed fallback is the verified
setting at bind. Each step confirms mode, calibration, peer, current
and voltage registers and coil coefficients. Up to eight high-power
bands can override the baseline coefficients with 100 mV hysteresis.
Drop a failed or interrupted binding and isolate the load before reset.

`outputs::Bank` exposes the logical wireless outputs through a temporary
`gpio::Output` and `gpio::Input` port. Supply physical lines and polarity
explicitly. A shared enable can be driven while the receiver client is
borrowed for direct charge. Separate QI control sends EPT and checks
that VOUT dropped. The baseline OTG selector requires an approved pair
of voltages. Arm the detection LDO before cutting the input during a
hold. Forward real DC status and pad-detect edges, then service the
debounce or release alarms. Held presence only affects notification.
Reverse mode requires a verified supply, including ready and available
when the upstream handshake is enabled. After a readiness loss, stop
the transmitter before restoring the rail and restarting the handshake.
`Controller::input_limiter` requests the primary charger's WCIN soft
limit for an online BPP receiver in a caller-selected charge stage.
Drive low before disconnecting the primary or changing profiles.

`firmware` decodes the OTP and SRAM build descriptors as raw version,
date and time fields. The installed OTP revision selects the EPP
calibration rule. A current sample exposes the signed die temperature
through `thermal::Zones`.

## Verification

T1 covers packet length, CRC, current role and power conversion.
Seven T3 Kani proofs check the power and packet fields, frequency
period, pin offsets, reverse handshake, FOD hysteresis and the current filter.
T2 covers both roles, lost writes, missed commands, cancellation,
firmware calibration, FOD retries, failed negotiation and complete
1024-byte transfers, GPIO polarity, debounce, transmit permission,
peer changes and profile transitions. Thirty-five tests include two
Exynos USI fence and sync audits and removal at 6,734 accesses. On x86-64 debug builds over USI,
future sizes in bytes are 992 for start, 1008 for receive, 1120 for
transmit, 1168 for high power, 1224 for send, 1056 for stop,
1248 for supply binding, 1016 for adjustment, 784 for firmware data and
880 for alignment. In a separate comparison with the C alignment
worker, 131,072 simulated samples matched the filtered loads, thresholds,
indications and 30,160 change events. These included 80 exact ties.
Criterion covers charge and data headers. The WASI demo negotiates EPP.

## Known gaps

The caller owns the physical wiring, peer authorization, high-power
load isolation, thermal policy and disconnect handling. The command
channel transports authentication payloads. It does not implement a
certificate service. The reference exposes firmware metadata and
command registers. It provides no RA9530 flash protocol. No firmware
programming, P9412 divider control, X/Y alignment data or analog coil
model is provided. No physical power-transfer tests.

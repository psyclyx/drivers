# CP thermal zones

`halos-cp-thermal` implements the host-reported temperature path from
[cp_thermal_zone.c](https://github.com/LineageOS/android_kernel_google_gs-6.1_google-modules/blob/25a95e4a29816368c4877c42d7c6865a75236164/radio/samsung/s5400/cp_thermal_zone.c). The same interface appears in
the S5300 driver. Its input is a measurement from the modem service.
The kernel reference provides no direct sensor bus for these zones.

## Integration

Configure one to nine sensor IDs and the subset with registered
thermal zones. Initially disable each host zone. Start the feed with
`Controller::start`. Publish a typed `Report` or parse a single Linux
`cp_temp` record containing a decimal sensor ID, trigger and signed
temperature. Temperatures are in millidegrees Celsius.

Process each returned `Update` before publishing another report. On
the first valid reading, enable its registered zone. A nonzero trigger
then requests a thermal evaluation, including for repeated readings.
Unregistered sensors remain readable in the local cache.

`Controller::temperature` distinguishes unknown IDs from missing
measurements. `thermal::Zones::cached_temperature` returns `None` for
either case. Invalidate a stale sensor before disabling its zone.
On disconnect `stop` invalidates every sensor and returns the mask
of zones to disable. Restarting waits for fresh samples.

## Verification

| Tier | Coverage |
| --- | --- |
| T0 | no_std, bare metal, wasm32, clippy and docs |
| T1 | Registration, signed parsing and two properties |
| T2 | Consumer model checks ordering, duplicate enables, stale records and removal at 19 message boundaries |
| T3 | Kani proofs for registration and first-sample isolation |

Eight native tests and two Kani harnesses. The WASI demo publishes
two reports and triggers one policy evaluation. All operations are
synchronous. An external comparison with the compiled
`cp_temp_store` matched 1,048,576 records over seven inputs, all 128
registration masks and two feed starts. It compared acceptance,
stored values and enable and notification actions on signed decimal
reports, including out-of-range indices. The Rust parser also rejects
trailing fields and integer overflow. Criterion builds. No benchmark numbers recorded.

The caller owns report provenance, freshness limits, registrations and
thermal policy. There is no MMIO, IRQ path or DMA to audit. No physical
hardware validation.

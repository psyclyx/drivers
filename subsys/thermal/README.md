# Thermal primitives

`Sensor` borrows the caller's bus to sample a calibrated input in
millidegrees Celsius. An adapter may borrow its acquisition engine
for one conversion. Recover the engine after an interrupted request
before lending it out again.

`Zones` is a read-only view of a driver's cached temperatures. Call
`cached_temperature` with the provider's own ID to get millidegrees
Celsius. An unknown, unavailable or stale reading returns `None`.
The owner updates and invalidates the cache. Sampling hardware,
handling IRQs and applying thermal policy remain with the caller.

`Window::around` selects the nearest falling and rising edges from
a slice of enabled `Trip` values in any order. Limits equal to the
reading drop out of the new window. Each driver maps missing edges
to its own hardware, for example a TSENS interrupt mask or the end
of a PMIC thermistor calibration curve.

`Curve` handles ADC drivers using negative temperature coefficient
thermistors. Supply at least two ordered points with decreasing
measurement and increasing temperature. Use the same units for
the measurement and the calibration points. Conversion saturates
at either endpoint. Inverse conversion rejects a trip outside the
calibrated interval. Both default methods round toward the colder
point. For devices that interpolate from the high-temperature end,
select `Rounding::Hotter` with `temperature_rounded` and
`threshold_rounded` before reducing the resolution of a hardware trip.

Seven native tests include four properties for large signed intervals
and monotonicity. A doc test covers cached and absent readings. Kani
checks that interpolation stays within the byte-sized input span and
that the selected trip edges strictly bracket a signed measurement.

## Cooling devices

`Cooling` accepts a state on a serialized control path. Use a direct
backend for a firmware service or `Connection` to lend a provider and
its external bus together. State zero releases the request. The range
of nonzero values belongs to the driver, including ordered frequency
limits and firmware temperature bands. Read `current` for the last
acknowledged state. Providers may require recovery after cancellation.

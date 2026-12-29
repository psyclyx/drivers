# halos-binary64

Use `Binary64::from_bits` and `to_bits` for IEEE 754 fields.
`scaled` converts to an integer in a caller-selected unit such as
nanodegrees. `from_scaled` encodes the ratio of an integer to that
scale. Both conversions round once to nearest with ties to even.
The codec uses integer operations throughout and allocates no storage.
It preserves any wire representation but refuses to convert infinities,
NaNs and out-of-range values to integers.

Six tests compare host conversions, edge vectors, numerical error
bounds and coordinate round trips. Five Kani harnesses check
classification, overflow, underflow and exact or halfway values.
The crate handles interchange only. The caller owns any arithmetic
on the physical quantities.

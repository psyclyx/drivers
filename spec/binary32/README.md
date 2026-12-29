# halos-binary32

IEEE 754 binary32 interchange fields for kernels that keep the floating
point unit disabled. Preserve wire bit patterns through
`Binary32::from_bits` and `to_bits`. Use `scaled` for sensor samples in
integer subunits, and `from_scaled` to encode a rational period, rate or
threshold. Each conversion rounds once to nearest with ties to even.
Nonfinite values, overflow and zero scale return `None` from the affected
conversion. There is no floating point arithmetic or allocation.

Six native tests cover boundary vectors, comparison to host conversions
and integer error bounds on arbitrary rational inputs. Five Kani
harnesses cover bit classification, tiny values, overflow and exact or
halfway cases. Numerical arithmetic and special-value propagation are
outside the scope of this wire codec.

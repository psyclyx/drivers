//! RPM message RAM. A dynamic, contiguous region accessed in
//! 32-bit words. linux: glink_rpm_parse_toc and glink_rpm_tx_write.
hw::regs! {
/// Origin of the caller's RPM mapping.
pub map RPM{
/// Offset relative to the mapping in 32-bit words.
RAM:u32=0,unordered;
}
}

//! RPM message RAM. A dynamic, contiguous region accessed in
//! 32-bit words. linux: glink_rpm_parse_toc and glink_rpm_tx_write.
hw::regs! {
/// Origin of the caller's RPM mapping.
pub map RPM{
/// Offset relative to the mapping in 32-bit words.
RAM:u32=0,unordered;
}
}

hw::regs! {
/// Where the secure processor looks for its FIFOs, `qcom,spss-addr` and
/// `qcom,spss-size` of its edge. They are next to each other on SM8850, so
/// the mapping starts at the address. linux: glink_spss_advertise_cfg
pub map SPSS {
    /// Physical address of the FIFOs.
    ADDR: u64 = 0;
    /// Their length in bytes with the header.
    SIZE: u32 = 8;
}
}

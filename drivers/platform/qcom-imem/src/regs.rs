//! Layout of each record, from the start of its device tree node.
hw::regs! {
    /// `qcom,msm-imem-dload-type`. linux: qcom-dload-mode.c.
    pub map DOWNLOAD {
        /// Where a crash dump goes.
        TARGET: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// `qcom,msm-imem-kaslr_offset`. linux: store_kaslr_offset.
    pub map KASLR {
        /// [`SLIDE_MAGIC`] while the offset is valid.
        SLIDE_VALID: u32 = 0x0;
        /// Low half.
        SLIDE_LOW: u32 = 0x4, unordered;
        /// High half.
        SLIDE_HIGH: u32 = 0x8, unordered;
    }
}
hw::regs! {
    /// `qcom,msm-imem-boot_stats`. linux: struct boot_stats.
    pub map BOOT {
        /// Counter values, start and end of each stage.
        STAMP: u32 = 0x0, array(8, 4), unordered;
    }
}
hw::regs! {
    /// `qcom,msm-imem-pil-disable-timeout`. linux: qcom_pil_info.c.
    pub map PIL {
        /// [`NO_TIMEOUT`] while a debugger wants no timeouts.
        TIMEOUT: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// `qcom,msm-imem-mss-dsm`. linux: add_mpss_dsm_mem_ssr_dump.
    pub map MODEM {
        /// Address and size of a partition in units of 64 KiB.
        PARTITION: u32 = 0x0, array(4, 4), unordered;
    }
}
hw::regs! {
    /// `qcom,msm-imem-diag-dload`. linux: struct dload_struct.
    pub map USB {
        /// USB product ID.
        PRODUCT: u32 = 0x0, unordered;
        /// Serial number, padded with zeros.
        SERIAL: u32 = 0x4, array(32, 4), unordered;
        /// [`PRODUCT_MAGIC`] while the product ID is valid.
        PRODUCT_VALID: u32 = 0x84;
        /// [`SERIAL_MAGIC`] while the serial number is valid.
        SERIAL_VALID: u32 = 0x88;
    }
}
/// linux: store_kaslr_offset.
pub const SLIDE_MAGIC: u32 = 0xdead_4ead;
/// linux: qcom_pil_timeouts_disabled.
pub const NO_TIMEOUT: u32 = 0x5344_4247;
/// linux: PID_MAGIC_ID.
pub const PRODUCT_MAGIC: u32 = 0x7143_2909;
/// linux: SERIAL_NUM_MAGIC_ID.
pub const SERIAL_MAGIC: u32 = 0x6194_5374;

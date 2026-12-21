//! linux: gs-chipid.c, drv_data_gs101, drv_data_gs201 and drv_data_zuma.
hw::regs! {
    /// Identity and calibration aperture.
    pub map CHIPID {
        /// Product, stepping and type.
        PRODUCT_ID:u32=0,unordered;
        /// Low and high unique ID words.
        UNIQUE_ID:u32=0x04,array(2,4),unordered;
        /// Revision and package.
        CHIPID_REV:u32=0x10,unordered;
        /// Adaptive supply voltage table, including the DVFS byte.
        ASV_TABLE:u8=0x9000,array(64,1),unordered;
        /// High-performance monitor ASV table.
        HPM_ASV:u8=0xa000,array(64,1),unordered;
        /// AP hardware tuning bytes.
        AP_HW_TUNE:u8=0xc300,array(32,1),unordered;
    }
}
/// Firmware DVFS version within ASV_TABLE.
pub const DVFS_VERSION: hw::Reg<u8> = ASV_TABLE.at(12, 1);

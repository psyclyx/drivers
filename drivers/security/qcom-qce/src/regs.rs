//! linux: drivers/crypto/msm/qcryptohw_50.h and qce50.c.
hw::regs! {
    /// QCE5 engine aperture.
    pub map QCE {
        /// Core version.
        CRYPTO_VERSION_REG: u32 = 0x0001_a000, unordered;
        /// Operation status and error clear.
        CRYPTO_STATUS_REG: u32 = 0x0001_a100, unordered;
        /// Secondary status.
        CRYPTO_STATUS2_REG: u32 = 0x0001_a104, unordered;
        /// Implemented engines.
        CRYPTO_ENGINES_AVAIL: u32 = 0x0001_a108, unordered;
        /// Complete input count.
        CRYPTO_SEG_SIZE_REG: u32 = 0x0001_a110, unordered;
        /// Start and append a result dump.
        CRYPTO_GOPROC_REG: u32 = 0x0001_a120;
        /// Cipher mode and key source.
        CRYPTO_ENCR_SEG_CFG_REG: u32 = 0x0001_a200, unordered;
        /// Cipher length.
        CRYPTO_ENCR_SEG_SIZE_REG: u32 = 0x0001_a204, unordered;
        /// Cipher offset.
        CRYPTO_ENCR_SEG_START_REG: u32 = 0x0001_a208, unordered;
        /// Cipher IV.
        CRYPTO_CNTR0_IV0_REG: u32 = 0x0001_a20c, array(4, 4), unordered;
        /// Counter mask.
        CRYPTO_CNTR_MASK_REG: u32 = 0x0001_a21c, unordered;
        /// CCM internal counter.
        CRYPTO_ENCR_CCM_INT_CNTR0_REG: u32 = 0x0001_a220, array(4, 4), unordered;
        /// XTS data unit.
        CRYPTO_ENCR_XTS_DU_SIZE_REG: u32 = 0x0001_a230, unordered;
        /// Remaining counter masks in descending word order.
        CRYPTO_CNTR_MASK_REG2: u32 = 0x0001_a234, array(3, 4), unordered;
        /// Authentication mode and key source.
        CRYPTO_AUTH_SEG_CFG_REG: u32 = 0x0001_a300, unordered;
        /// Authenticated length.
        CRYPTO_AUTH_SEG_SIZE_REG: u32 = 0x0001_a304, unordered;
        /// Authentication offset.
        CRYPTO_AUTH_SEG_START_REG: u32 = 0x0001_a308, unordered;
        /// Authentication state.
        CRYPTO_AUTH_IV0_REG: u32 = 0x0001_a310, array(16, 4), unordered;
        /// CCM block zero.
        CRYPTO_AUTH_INFO_NONCE0_REG: u32 = 0x0001_a350, array(4, 4), unordered;
        /// Hash byte count.
        CRYPTO_AUTH_BYTECNT0_REG: u32 = 0x0001_a390, array(4, 4), unordered;
        /// Pipe, burst and byte order.
        CRYPTO_CONFIG_REG: u32 = 0x0001_a400, unordered;
        /// Slot of the pipe key table on version 6.
        CRYPTO_KM_KEY_INDEX: u32 = 0x0001_a404, unordered;
        /// Automatic clock gating, from version 5.9.
        CRYPTO_PWR_CTRL: u32 = 0x0001_a408, unordered;
        /// Start an authorized hardware-key transfer.
        CRYPTO_GOPROC_QC_KEY_REG: u32 = 0x0001_b000;
        /// Encryption key.
        CRYPTO_ENCR_KEY0_REG: u32 = 0x0001_d000, array(8, 4), unordered;
        /// XTS tweak key.
        CRYPTO_ENCR_XTS_KEY0_REG: u32 = 0x0001_d020, array(8, 4), unordered;
        /// Authentication key.
        CRYPTO_AUTH_KEY0_REG: u32 = 0x0001_d040, array(16, 4), unordered;
    }
}
/// Unlock configuration.
pub const CRYPTO_CONFIG_RESET: u32 = 0x000e_01ef;
/// Gate the clocks of the idle core.
pub const CRYPTO_AUTO_SHUTDOWN_EN: u32 = 1;
/// DMA payload byte order.
pub const CRYPTO_LITTLE_ENDIAN_MASK: u32 = 1 << 9;
/// CCM tag mismatch.
pub const CRYPTO_MAC_FAILED: u32 = 1 << 31;
/// Software, bus, FIFO and protection errors.
pub const CRYPTO_ERROR_MASK: u32 = 0x001f_c001;
/// Authentication and encryption active.
pub const CRYPTO_BUSY: u32 = 3 << 8;
/// Start, append results and clear context.
pub const CRYPTO_GO: u32 = 7;
/// Last authentication block.
pub const CRYPTO_LAST: u32 = 1 << 16;
/// First authentication block.
pub const CRYPTO_FIRST: u32 = 1 << 17;
/// Authenticate after encryption.
pub const CRYPTO_AUTH_AFTER: u32 = 1 << 14;
/// Encrypt direction.
pub const CRYPTO_ENCODE: u32 = 1 << 10;
/// Final CCM segment.
pub const CRYPTO_LAST_CCM: u32 = 1 << 13;
/// Securely provisioned cipher pipe key.
pub const CRYPTO_USE_PIPE_KEY_ENCR: u32 = 1 << 15;
/// Hardware cipher key.
pub const CRYPTO_USE_HW_KEY_ENCR: u32 = 1 << 14;
/// Securely provisioned authentication pipe key.
pub const CRYPTO_USE_PIPE_KEY_AUTH: u32 = 1 << 19;
/// Hardware authentication key.
pub const CRYPTO_USE_HW_KEY_AUTH: u32 = 1 << 18;
hw::flags! {
/// CRYPTO_ENGINES_AVAIL engine selectors.
pub struct Engines(u32){
/// AES cipher.
AES=0,"CRYPTO_ENCR_AES_SEL";
/// DES cipher.
DES=1,"CRYPTO_DES_SEL";
/// SNOW 3G cipher.
SNOW3G=2,"CRYPTO_ENCR_SNOW3G_SEL";
/// KASUMI cipher.
KASUMI=3,"CRYPTO_ENCR_KASUMI_SEL";
/// SHA.
SHA=4,"CRYPTO_SHA_SEL";
/// AES authentication.
AUTH_AES=6,"CRYPTO_AUTH_AES_SEL";
/// SNOW 3G authentication.
AUTH_SNOW3G=7,"CRYPTO_AUTH_SNOW3G_SEL";
/// KASUMI authentication.
AUTH_KASUMI=8,"CRYPTO_AUTH_KASUMI_SEL";
}
}

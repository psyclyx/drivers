//! 16-bit big-endian I²C offsets. Data registers are one byte each.
//! Linux `include/linux/mfd/slg51002.h`.

/// Three-byte little-endian product pattern.
pub const SYSCTL_PATN_ID_B0: u16 = 0x1105;
/// LDO enable bits or sequencer controls, depending on the mode.
pub const SYSCTL_MATRIX_CONF_A: u16 = 0x110d;
/// Fault history, read during probe.
pub const SYSCTL_FAULT_LOG1: u16 = 0x1115;
/// System events.
pub const SYSCTL_EVENT: u16 = 0x1116;
/// System condition.
pub const SYSCTL_STATUS: u16 = 0x1117;
/// System interrupt mask.
pub const SYSCTL_IRQ_MASK: u16 = 0x1118;
/// Read test access state or write zero to leave it.
pub const SYSCTL_TEST_EN: u16 = 0x1119;
/// First of four protected-mode command bytes.
pub const SW_TEST_MODE_1: u16 = 0x111a;
/// Startup current selection in bits 7..5.
pub const LDO_HP_STARTUP_ILIM: u16 = 0x1133;
/// First physical pin configuration.
pub const IO_GPIO1_CONF: u16 = 0x1500;
/// Sampled pad values.
pub const IO_GPIO_STATUS: u16 = 0x1506;
/// First GPIO output in the programmable mux.
pub const GPIO1_CTRL: u16 = 0x1710;
/// Resource up and down slot selectors.
pub const PWRSEQ_RESOURCE_EN_0: u16 = 0x1900;
/// First slot's minimum duration.
pub const PWRSEQ_SLOT_TIME_MIN_UP0: u16 = 0x1906;
/// Maximum durations for pairs of slots.
pub const PWRSEQ_SLOT_TIME_MAX_CONF_A: u16 = 0x1912;
/// OTP CRC event.
pub const OTP_EVENT: u16 = 0x782b;
/// OTP CRC interrupt mask.
pub const OTP_IRQ_MASK: u16 = 0x782d;

/// Readback bit indicating protected access.
pub const TEST_EN_ON: u8 = 1 << 2;
/// Pin configured as output.
pub const GPIO_DIR: u8 = 1 << 7;
/// Current limit indication in EVENT, STATUS or IRQ_MASK.
pub const ILIM: u8 = 1;
/// Output in regulation.
pub const VOUT_OK: u8 = 2;
/// High temperature warning.
pub const HIGH_TEMP: u8 = 1;
/// System matrix event.
pub const MATRIX_EVENT: u8 = 2;
/// Bypass selected on a capable regulator.
pub const BYPASS: u8 = 1;
/// OTP read or checksum error.
pub const OTP_CRC: u8 = 1;

/// Register grouping of one LDO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LdoRegs {
    /// Requested voltage selector.
    pub vsel: u16,
    /// First of the minimum and maximum fuse limit registers.
    pub minv: u16,
    /// Bypass selection.
    pub trim2: u16,
    /// Startup current.
    pub conf1: u16,
    /// Functional current.
    pub conf2: u16,
    /// Effective output selector.
    pub actual: u16,
    /// Latched events.
    pub event: u16,
    /// Live status.
    pub status: u16,
    /// Interrupt mask.
    pub mask: u16,
}
impl LdoRegs {
    /// LDO6..8 have an extra trim byte before CONF1.
    pub(crate) const fn at(vsel: u16, extra_trim: bool) -> Self {
        let conf1 = vsel + 0x64 + extra_trim as u16;
        Self {
            vsel,
            minv: vsel + 0x60,
            trim2: vsel + 0x63,
            conf1,
            conf2: conf1 + 1,
            actual: conf1 + 2,
            event: vsel + 0xc0,
            status: vsel + 0xc1,
            mask: vsel + 0xc2,
        }
    }
}

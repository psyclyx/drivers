//! QPNP summary registers and STAT test controls.
//! linux: drivers/mfd/qcom-i2c-pmic.c.
pub use spmi::irq::{EN_CLR, EN_SET, LATCHED_CLR, LATCHED_STS, PENDING_STS, RT_STS, SET_TYPE};
/// Page holding the interrupt summary.
pub const I2C_INTR_STATUS_PAGE: u8 = 5;
/// One bit per mapped peripheral, eight per byte.
pub const I2C_INTR_STATUS_BASE: u8 = 0x50;
/// Interrupt test mode.
pub const INT_TEST: u8 = 0xe0;
/// Test signal vector.
pub const INT_TEST_VAL: u8 = 0xe1;
/// Route injected signals to the IRQ logic.
pub const INT_TEST_MODE_EN_BIT: u8 = 0x80;

//! Per-version placement of the USB PCS. The DP common block at offset 0
//! is the same in every version this driver knows.
use crate::{Write, regs as r};
use hw::Reg;

/// USB PCS registers, tuning banks and power domain of one PHY version.
#[derive(Debug, Clone, Copy)]
pub struct Layout {
    /// PCS and SerDes reset.
    pub sw_reset: Reg<u32>,
    /// PCS power, active low power down.
    pub power_down: Reg<u32>,
    /// PCS and SerDes start.
    pub start: Reg<u32>,
    /// PCS readiness.
    pub status: Reg<r::PcsStatus>,
    /// Autonomous wake selection.
    pub autonomous: Reg<u32>,
    /// Wake acknowledgement.
    pub wake_clear: Reg<u32>,
    /// Wake latch.
    pub wake_status: Reg<u32>,
    /// Active-low clamp.
    pub clamp: Reg<u32>,
    /// Half-open ranges a tuning program may write.
    pub tuning: &'static [(usize, usize)],
    /// The PHY has a power domain of its own, dropped in suspend.
    pub domain: bool,
    /// Pulse the common reset before routing.
    /// linux: `usb_qmp_update_portselect_phymode`.
    pub pulse: bool,
    /// This driver has the version's DP tables.
    pub dp: bool,
}

impl Layout {
    /// QMP v3, as in the SDM845 and SM4350.
    pub const V3: Self = Self {
        sw_reset: r::PCS_SW_RESET,
        power_down: r::PCS_POWER_DOWN_CONTROL,
        start: r::PCS_START_CONTROL,
        status: r::PCS_PCS_STATUS,
        autonomous: r::PCS_AUTONOMOUS_MODE_CTRL,
        wake_clear: r::PCS_LFPS_RXTERM_IRQ_CLEAR,
        wake_status: r::PCS_LFPS_RXTERM_IRQ_SOURCE_STATUS,
        clamp: r::PCS_MISC_CLAMP_ENABLE,
        tuning: &[
            (0x1000, 0x1a00),
            (0x1c0c, 0x1cd8),
            (0x1ce0, 0x1d64),
            (0x1da8, 0x1dfc),
            (0x1e0c, 0x1e18),
        ],
        domain: false,
        pulse: false,
        dp: true,
    };

    /// SM8850, from `qcom,qmp-phy-reg-offset` of `ssphy@88e8000`. The wake
    /// latch is `QPHY_V8_PCS_USB_LFPS_RXTERM_IRQ_SOURCE_STATUS` in
    /// `phy-qcom-qmp-pcs-usb-v8.h`, from the same base as its neighbours.
    pub const SM8850: Self = Self {
        sw_reset: r::V8_PCS_SW_RESET,
        power_down: r::V8_PCS_POWER_DOWN_CONTROL,
        start: r::V8_PCS_START_CONTROL,
        status: r::V8_PCS_STATUS,
        autonomous: r::V8_PCS_AUTONOMOUS_MODE_CTRL,
        wake_clear: r::V8_PCS_LFPS_RXTERM_IRQ_CLEAR,
        wake_status: r::V8_PCS_LFPS_RXTERM_IRQ_SOURCE_STATUS,
        clamp: r::V8_PCS_MISC_CLAMP_ENABLE,
        tuning: &[(0x1000, 0x1c00), (0x1e48, 0x2000), (0x2118, 0x2200)],
        domain: true,
        pulse: true,
        dp: false,
    };

    /// The write is aligned and stays in the tuning banks. The lifecycle,
    /// wake and common registers belong to the driver.
    #[must_use]
    pub const fn accepts(&self, write: &Write) -> bool {
        let offset = write.reg.offset;
        let mut i = 0;
        while i < self.tuning.len() {
            let (start, end) = self.tuning[i];
            if offset >= start && offset < end {
                return offset.is_multiple_of(4);
            }
            i += 1;
        }
        false
    }
}

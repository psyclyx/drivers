//! USB core-relative offsets. Linux `drivers/usb/dwc3/dwc3-msm.c`,
//! `dbm_1_5_regtable` and `core.h`. Interrupter zero belongs to the core.
use crate::{Error, Fault, Result};
use hw::{Mmio, Reg};

/// Last power and offload registers sit within this core aperture.
pub const SIZE: usize = 0x10_0000;
/// Base of the wrapper's scratch registers in the core mapping.
pub const QSCRATCH: usize = 0xf_8800;

hw::regs! {
    /// Wrapper and shared core controls.
    pub map MSM {
        /// Enable L1 suspend thresholds for hosts.
        GUCTL1: u32 = 0xc11c, unordered;
        /// Core identification.
        GSNPSID: u32 = 0xc120, unordered;
        /// Legacy LTSSM state.
        GDBGLTSSM: u32 = 0xc164, unordered;
        /// Release number of the DWC USB 3.1 core.
        VER_NUMBER: u32 = 0xc1a0, unordered;
        /// UTMI suspend controls.
        GUSB2PHYCFG: u32 = 0xc200, unordered;
        /// PIPE receive detection and suspension.
        GUSB3PIPECTL: u32 = 0xc2c0, unordered;
        /// GSI event address low.
        GEVNTADRLO: u32 = 0xc410, array(31,16);
        /// High address, interrupt number and event type.
        GEVNTADRHI: u32 = 0xc414, array(31,16);
        /// Size and interrupt mask.
        GEVNTSIZ: u32 = 0xc418, array(31,16);
        /// Acknowledge event bytes.
        GEVNTCOUNT: u32 = 0xc41c, array(31,16), unordered;
        /// Host transfer retry policy.
        GUCTL3: u32 = 0xc60c, unordered;
        /// Host inactivity timers.
        GUCTL5: u32 = 0xc638, unordered;
        /// Physical endpoint command dwords, supplied to GSI.
        DEPCMD: u32 = 0xc80c, array(32,16);
        /// DWC USB 3.1 link clock counts on U3 exit.
        LU3LFPSRXTIM: u32 = 0xd010, unordered;
        /// DWC USB 3.1 link-local LTSSM state.
        LINK_GDBGLTSSM: u32 = 0xd050, unordered;
        /// DBM 1.5 endpoint mode and USB mapping.
        EP_CFG: u32 = 0xf_8000, array(8,4);
        /// DBM data FIFO sizes.
        DATA_FIFO_SIZE: u32 = 0xf_8080, array(8,4);
        /// DBM FIFO address low.
        DATA_FIFO_LSB: u32 = 0xf_8100, array(8,8);
        /// DBM FIFO address high.
        DATA_FIFO_MSB: u32 = 0xf_8104, array(8,8);
        /// DBM address enable.
        DATA_FIFO_ADDR_EN: u32 = 0xf_8200;
        /// DBM size enable.
        DATA_FIFO_SIZE_EN: u32 = 0xf_8204;
        /// Enable per-channel completion interrupt.
        DBG_CNFG: u32 = 0xf_8208, unordered;
        /// DBM and endpoint resets.
        SOFT_RESET: u32 = 0xf_820c, unordered;
        /// High / SuperSpeed mode.
        GEN_CFG: u32 = 0xf_8210, unordered;
        /// DBM mirror of the core event ring base.
        DBM_GEVNTADR_LSB: u32 = 0xf_8260;
        /// DBM event address high.
        DBM_GEVNTADR_MSB: u32 = 0xf_8264;
        /// DBM event ring length.
        DBM_GEVNTSIZ: u32 = 0xf_8268;
        /// Prevent further transfer updates.
        DISABLE_UPDXFER: u32 = 0xf_8298, unordered;
        /// USB 2 clock selection, DBM enable.
        GENERAL_CFG: u32 = 0xf_8808, unordered;
        /// Software UTMI VBUS indication.
        HS_PHY_CTRL: u32 = 0xf_8810, unordered;
        /// Software PIPE power present.
        SS_PHY_CTRL: u32 = 0xf_8830, unordered;
        /// Power notifications, W1C.
        PWR_EVNT_IRQ_STAT: Power = 0xf_8858, unordered;
        /// Power notification enables.
        PWR_EVNT_IRQ_MASK: u32 = 0xf_885c, unordered;
        /// GSI register bank with caller-supplied layout.
        GSI: u32 = 0xf_8860, region;
        /// Raw PHY status.
        USB_STS: u32 = 0xf_88f8, unordered;
    }
}

hw::regs! {
    /// Firmware's switch for the whole USB interface, in TCSR.
    pub map TCSR {
        /// 0xf while the interface is enabled.
        USB_INT_DYN_EN_DIS: u32 = 0, unordered;
    }
}

hw::regs! {
    /// Optional AHB-to-PHY bridge in its own aperture.
    pub map AHB {
        /// Read and write wait states.
        TOP_CFG: u32 = 0x10, unordered;
    }
}

hw::bitfield! {
    /// Latched power transitions.
    pub struct Power(u32) {
        /// PIPE entered P3.
        IN_P3: [2],
        /// PIPE left P3.
        OUT_P3: [3],
        /// UTMI entered L2.
        IN_L2: [4],
        /// UTMI left L2.
        OUT_L2: [5],
        /// RX left electrical idle.
        OUT_RX_ELECIDLE: [12],
        /// Gadget left L1.
        OUT_L1: [13],
    }
}

/// Software clock source.
pub const PIPE_UTMI_CLK_SEL: u32 = 1;
/// Wrapper enables DBM.
pub const DBM_EN: u32 = 1 << 1;
/// Software PIPE PHY status.
pub const PIPE3_PHYSTATUS_SW: u32 = 1 << 3;
/// Disable the PIPE clock for source changes.
pub const PIPE_UTMI_CLK_DIS: u32 = 1 << 8;
/// Valid VBUS on UTMI.
pub const UTMI_OTG_VBUS_VALID: u32 = 1 << 20;
/// LANE0 power present.
pub const LANE0_PWR_PRESENT: u32 = 1 << 24;
/// UTMI suspend request.
pub const USB2_SUSPHY: u32 = 1 << 6;
/// UTMI sleep indication.
pub const ENBLSLPM: u32 = 1 << 8;
/// Host threshold.
pub const L1_SUSP_THRLD_EN_FOR_HOST: u32 = 1 << 8;
/// Drive TEST_J and TEST_K the way eUSB2 expects.
pub const EUSB2OPMODE: u32 = 1 << 14;
/// One more UTMI clock between packets, in a three-bit field.
pub const IP_GAP_ADD_ON: u32 = 1 << 21;
/// Mask of [`IP_GAP_ADD_ON`].
pub const IP_GAP_ADD_ON_MASK: u32 = 7 << 21;
/// Opmode on high-speed host resume for PHYs from other vendors.
pub const RESUME_OPMODE_HS_HOST: u32 = 1 << 10;
/// No retry of a refused USB 2 transfer below the scheduler.
pub const USB20_RETRY_DISABLE: u32 = 1 << 16;
/// Hold the U2/U3 receive detection timer while suspended.
pub const ESSINACT_RXDET_TIMER: u32 = 1 << 29;
/// UTMI is not suspended.
pub const UTMI_SUSPEND_N: u32 = 1 << 4;
/// PIPE suspend request.
pub const USB3_SUSPHY: u32 = 1 << 17;
/// Suppress receive detection during U3.
pub const DISRXDETU3: u32 = 1 << 22;
/// W1C events serviced by this driver.
pub const EVENTS: u32 = 0x303c;
/// Wake events armed only while clocks are gated.
pub const WAKE: u32 = (1 << 3) | (1 << 5) | (1 << 12);
/// DBM controller reset.
pub const DBM_SFT_RST: u32 = 1 << 31;

#[inline]
pub(crate) fn read(m: &impl Mmio, reg: Reg<u32>) -> Result<u32> {
    match m.read(reg) {
        u32::MAX => Err(Error::Gone),
        value => Ok(value),
    }
}

#[inline]
pub(crate) fn status(m: &impl Mmio) -> Result<Power> {
    let status = m.read(PWR_EVNT_IRQ_STAT);
    if status.raw() == u32::MAX {
        Err(Error::Gone)
    } else {
        Ok(status)
    }
}

#[inline]
pub(crate) fn ack(m: &impl Mmio, bits: u32) -> Result<()> {
    m.write(PWR_EVNT_IRQ_STAT, Power::from(bits & EVENTS));
    // Drain the W1C before returning the parent interrupt. A new edge
    // remains pending even if it uses the same bit as the old one.
    status(m)?;
    Ok(())
}

pub(crate) fn write(m: &impl Mmio, reg: Reg<u32>, wanted: u32) -> Result<()> {
    m.write(reg, wanted);
    let got = read(m, reg)?;
    if got != wanted {
        return Err(Fault::Readback {
            offset: reg.offset,
            wanted,
            got,
        }
        .into());
    }
    Ok(())
}

pub(crate) fn update(m: &impl Mmio, reg: Reg<u32>, mask: u32, wanted: u32) -> Result<()> {
    let value = (read(m, reg)? & !mask) | (wanted & mask);
    m.write(reg, value);
    let got = read(m, reg)? & mask;
    if got != value & mask {
        return Err(Fault::Readback {
            offset: reg.offset,
            wanted: wanted & mask,
            got,
        }
        .into());
    }
    Ok(())
}

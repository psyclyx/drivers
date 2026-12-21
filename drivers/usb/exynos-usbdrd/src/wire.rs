//! EUSB reference dividers, tuning fields, lane routing and DP PLL settings.
use crate::regs::eusb::{Rx, Tx};
use dp::{Drive, Rate};
use hw::bits::Field;
use usb_pd::typec::Orientation;

/// Supported external reference frequencies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reference {
    /// 19.2 MHz.
    Mhz19_2,
    /// 20 MHz.
    Mhz20,
    /// 24 MHz.
    Mhz24,
    /// 26 MHz.
    Mhz26,
    /// 48 MHz.
    Mhz48,
}
/// Revision of the Synopsys eUSB2 transceiver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Revision {
    /// 4 nm with reset charge-pump bias.
    V700,
    /// 4 nm with zero charge-pump bias.
    V701,
    /// 3 nm with revised loop parameters.
    V702,
}

/// Reference selector and eUSB PLL dividers.
/// linux: `phy-exynos-eusb.c` phy_exynos_eusb_initiate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pll {
    /// REF_FREQ_SEL encoding.
    pub select: u32,
    /// Feedback divider.
    pub feedback: u32,
    /// Input divider.
    pub reference: u32,
    /// Clear CPBIAS_CNTRL.
    pub clear_bias: bool,
    /// Override INT, GMP, VREF and this PROP_CNTRL.
    pub proportional: Option<u32>,
}
impl Reference {
    /// Compute the settings for one silicon revision.
    #[must_use]
    pub const fn pll(self, revision: Revision) -> Pll {
        let (select, feedback, reference) = match self {
            Self::Mhz19_2 => (0, 368, 0),
            Self::Mhz20 => (1, 352, 0),
            Self::Mhz24 => (2, 288, 0),
            Self::Mhz26 => (3, 263, 0),
            Self::Mhz48 => (2, 288, 1),
        };
        let proportional = match (self, revision) {
            (Self::Mhz19_2, Revision::V702) => Some(8),
            (Self::Mhz26, Revision::V702) => Some(7),
            _ => None,
        };
        Pll {
            select,
            feedback,
            reference,
            clear_bias: !matches!(revision, Revision::V700),
            proportional,
        }
    }
}

/// eUSB analogue settings. Individual fields retain unrelated bits.
/// linux: `phy-exynos-eusb.c` phy_exynos_eusb_tune.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EusbTune {
    /// Full- and low-speed edge control.
    Slew(u8),
    /// Full- and low-speed reference level.
    FslsVref(u8),
    /// Full- and low-speed regulator bypass.
    Bypass(bool),
    /// High-speed voltage reference.
    HsVref(u8),
    /// High-speed crossing point.
    Crossing(u8),
    /// Pre-emphasis.
    Pre(u8),
    /// Transmitter resistance.
    Resistance(u8),
    /// Rise time.
    Rise(u8),
    /// Receiver equalization.
    Ctle(u8),
    /// High-speed receive termination.
    Termination(bool),
    /// High-speed receive tuning.
    Receive(u8),
    /// Complete low halfwords of TXTUNE and RXTUNE.
    Pair(u16, u16),
}
impl EusbTune {
    /// Return the updated pair, or None for an out-of-range field value.
    #[must_use]
    pub fn apply(self, tx: Tx, rx: Rx) -> Option<(Tx, Rx)> {
        fn fits(f: Field<u32>, v: u8) -> bool {
            u32::from(v) <= f.mask() >> f.shift
        }
        let transmit = |f, v| fits(f, v).then(|| (tx.with(f, u32::from(v)), rx));
        let receive = |f, v| fits(f, v).then(|| (tx, rx.with(f, u32::from(v))));
        match self {
            Self::Slew(v) => transmit(Tx::FSLS_SLEW_RATE, v),
            Self::FslsVref(v) => transmit(Tx::FSLS_VREF_TUNE, v),
            Self::Bypass(v) => transmit(Tx::FSLS_VREG_BYPASS, u8::from(v)),
            Self::HsVref(v) => transmit(Tx::HS_VREF_TUNE, v),
            Self::Crossing(v) => transmit(Tx::HS_XV, v),
            Self::Pre(v) => transmit(Tx::PREEMP, v),
            Self::Resistance(v) => transmit(Tx::RES, v),
            Self::Rise(v) => transmit(Tx::RISE, v),
            Self::Ctle(v) => receive(Rx::EQ_CTLE, v),
            Self::Termination(v) => receive(Rx::HS_TERM_EN, u8::from(v)),
            Self::Receive(v) => receive(Rx::HS_TUNE, v),
            Self::Pair(a, b) => Some((
                Tx((tx.0 & 0xffff_0000) | u32::from(a)),
                Rx((rx.0 & 0xffff_0000) | u32::from(b)),
            )),
        }
    }
}

/// USB tuning, applied through the parallel CR port and the link LCSR.
/// linux: `phy-exynos-snps-usbdp.c` phy_exynos_snps_usbdp_tune_each_cr.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UsbTune {
    /// Gen1 pre-cursor.
    Pre1(u8),
    /// Gen1 main tap.
    Main1(u8),
    /// Gen1 post-cursor.
    Post1(u8),
    /// Gen2 pre-cursor.
    Pre2(u8),
    /// Gen2 main tap.
    Main2(u8),
    /// Gen2 post-cursor.
    Post2(u8),
    /// Common transmitter voltage.
    Swing(u8),
    /// Receiver attenuation.
    Attenuation(u8),
    /// Analogue front end gain.
    Gain(u8),
    /// Receiver CTLE boost.
    Boost(u8),
    /// Receiver termination.
    RxTerm(u8),
    /// Transmitter termination.
    TxTerm(u8),
    /// RX detect time.
    Detect(u16),
}
impl UsbTune {
    /// Check the exact field width before power-up.
    #[must_use]
    pub const fn valid(self) -> bool {
        match self {
            Self::Pre1(v)
            | Self::Main1(v)
            | Self::Post1(v)
            | Self::Pre2(v)
            | Self::Main2(v)
            | Self::Post2(v) => v < 64,
            Self::Swing(v) | Self::Attenuation(v) | Self::RxTerm(v) | Self::TxTerm(v) => v < 8,
            Self::Gain(v) => v < 16,
            Self::Boost(v) => v < 32,
            Self::Detect(v) => v < 1024,
        }
    }
}

/// Lane-specific CR offsets for a USB pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pair {
    /// TX offset from the lane-zero register.
    pub tx: u16,
    /// RX offset from the lane-zero register.
    pub rx: u16,
}
impl Pair {
    /// CC1 uses lanes 0 and 1. CC2 uses lanes 3 and 2.
    /// linux: `CRREG_LANE_TX` and `CRREG_LANE_RX`.
    #[must_use]
    pub const fn for_port(orientation: Orientation) -> Self {
        match orientation {
            Orientation::Cc1 => Self { tx: 0, rx: 0x100 },
            Orientation::Cc2 => Self {
                tx: 0x300,
                rx: 0x200,
            },
        }
    }
}

/// Synopsys PHY transmitter coefficients for a DisplayPort training step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Equalizer {
    /// Main cursor.
    pub main: u8,
    /// Post-cursor.
    pub post: u8,
    /// CR RBOOST and override.
    pub boost: u16,
}
/// The pre-cursor is zero for all these legal combinations.
/// linux: `cal_9865/dp_reg.c` phy_eq_hbr0_1, phy_eq_hbr2_3.
#[must_use]
pub const fn equalizer(rate: Rate, drive: Drive) -> Equalizer {
    let fast = matches!(rate, Rate::Hbr2 | Rate::Hbr3);
    let post = match (drive.swing(), drive.pre(), fast) {
        (0, 1, false) => 5,
        (0, 1, true) => 4,
        (0, 2, false) => 10,
        (0, 2, true) | (2, 1, true) => 8,
        (0, 3, false) => 20,
        (0, 3, true) => 14,
        (1, 1, false) => 7,
        (1, 1, true) => 6,
        (1, 2, false) => 15,
        (1, 2, true) => 11,
        (2, 1, false) => 9,
        _ => 0,
    };
    let base = match drive.swing() {
        0 => 21,
        1 => 31,
        2 => 43,
        _ => 62,
    };
    Equalizer {
        main: base + post,
        post,
        boost: if fast { 0x70 } else { 0x40 },
    }
}

/// DP MPLL-B settings for a 19.2 MHz input.
/// linux: `cal_9865/dp_reg.c` dpphy_reg_set_mpllb.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Mpllb {
    /// Integral charge pump gain.
    pub integral: u32,
    /// Proportional charge pump current.
    pub prop: u32,
    /// Fractional-N quotient.
    pub quotient: u32,
    /// Oscillator range.
    pub vco: u32,
    /// Oscillator multiplier.
    pub multiplier: u32,
    /// TX clock divider.
    pub div: u32,
    /// Voltage-to-current converter.
    pub v2i: u32,
    /// Downspread excursion.
    pub peak: u32,
    /// Downspread step size.
    pub step: u32,
}
/// Compute the spread-dependent oscillator program.
#[must_use]
pub const fn mpllb(rate: Rate, spread: bool) -> Mpllb {
    let (integral, prop, quotient, vco, multiplier, div, v2i, peak, step) = match rate {
        Rate::Rbr => (0x41, 0x1c, 0xc000, 3, 0x130, 2, 2, 0xd800, 0x1_6ae1),
        Rate::Hbr => (0x43, 0x14, 0xa000, 3, 0xf8, 1, 3, 0xb400, 0x1_2e66),
        Rate::Hbr2 => (0x43, 0x14, 0xa000, 3, 0xf8, 0, 3, 0xb400, 0x1_2e66),
        Rate::Hbr3 => (0x43, 0x19, 0xf000, 2, 0x184, 0, 3, 0x1_0e00, 0x1_c59a),
    };
    Mpllb {
        integral,
        prop,
        quotient,
        vco,
        multiplier,
        div,
        v2i,
        peak: if spread { peak } else { 0 },
        step: if spread { step } else { 0 },
    }
}

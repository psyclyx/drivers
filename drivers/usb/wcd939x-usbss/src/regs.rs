//! Registers of the switch that this driver writes, in replay order.
//! linux: `drivers/soc/qcom/wcd-usbss-registers.h`, `wcd-usbss-reg-masks.h`.
//!
//! An address is a page (high byte) and an offset. The page is written to
//! offset 0 when it changes.

/// Page select, at the same offset in every page.
pub const PAGE: u8 = 0x00;

macro_rules! table {
    ($($(#[$doc:meta])* $name:ident = $addr:literal,)*) => {
        /// A register with a shadow copy in the controller.
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        #[repr(u8)]
        pub enum Reg { $($(#[$doc])* $name,)* }
        impl Reg {
            /// Every register, in the order a recovery replays them.
            pub const ALL: &'static [Self] = &[$(Self::$name,)*];
            /// Page and offset.
            #[must_use]
            pub const fn address(self) -> u16 {
                match self { $(Self::$name => $addr,)* }
            }
        }
    };
}
table! {
    /// Charge pump enable.
    PmpEn = 0x001,
    /// Charge pump output. Bit 5 is set in the liquid detection modes,
    /// bit 6 while a headset is attached to a 2.0 switch.
    PmpOut1 = 0x002,
    /// Charge pump clock.
    PmpClk = 0x004,
    /// D+ protection enable and threshold.
    DpEn = 0x01e,
    /// D+ comparator bias. Bit 0 is the 2K pulldown.
    DpBias = 0x01f,
    /// D+/D- dynamic boost.
    DpDnMisc1 = 0x020,
    /// D- protection enable and threshold.
    DnEn = 0x021,
    /// D- comparator bias. Bit 0 is the 2K pulldown.
    DnBias = 0x022,
    /// SBU1 protection enable and threshold.
    Mg1En = 0x024,
    /// SBU1 comparator bias. Bit 0 is the 2K pulldown, bit 3 the dynamic boost.
    Mg1Bias = 0x025,
    /// SBU1 dynamic boost.
    Mg1Misc = 0x027,
    /// SBU2 protection enable and threshold.
    Mg2En = 0x028,
    /// SBU2 comparator bias, laid out like SBU1.
    Mg2Bias = 0x029,
    /// SBU2 dynamic boost.
    Mg2Misc = 0x02b,
    /// Bias top. Bit 5 disables the 1M and 400K pulldowns on D+/D-.
    BiasTop = 0x02c,
    /// External linearizer enable.
    ExtLinEn = 0x03d,
    /// External switch control.
    ExtSwCtrl1 = 0x043,
    /// Software linearizer control.
    SwLinCtrl1 = 0x050,
    /// Protection fuse override.
    FsmOverride = 0x063,
    /// AUXP common mode threshold.
    AuxpThresh = 0x080,
    /// AUXP leakage canceller.
    AuxpCtl = 0x081,
    /// AUXM common mode threshold.
    AuxmThresh = 0x082,
    /// Linearizer DC trim 2.
    DcTrim2 = 0x091,
    /// Linearizer DC trim 3.
    DcTrim3 = 0x092,
    /// Charge pump LDO. Holds [`SENTINEL`] so that a reset can be seen.
    CpldoCtl2 = 0x0a1,
    /// Switch positions. Replayed before the enables.
    SwitchSelect0 = 0x404,
    /// Ground switch position.
    SwitchSelect1 = 0x405,
    /// Switch enables.
    SwitchEnable = 0x403,
    /// Right switch delay.
    DelayR = 0x40d,
    /// Microphone switch delay.
    DelayMic = 0x40e,
    /// Left switch delay.
    DelayL = 0x411,
    /// Sequencer mode.
    FunctionEnable = 0x413,
    /// Equalizer.
    Equalizer1 = 0x415,
    /// Mode, oscillator and standby.
    SsCntl = 0x419,
    /// Audio sequencer strobe.
    AudioFsmStart = 0x433,
    /// Left speaker to external resistance ratio.
    RatioL = 0x461,
    /// Right speaker to external resistance ratio.
    RatioR = 0x463,
    /// Left ground tap.
    TapGndL = 0x469,
    /// Right ground tap.
    TapGndR = 0x46b,
    /// Left audio coefficient K5.
    AudCoefLK5 = 0x480,
    /// Right audio coefficient K5.
    AudCoefRK5 = 0x48d,
    /// Left ground coefficient K2.
    GndCoefLK2 = 0x494,
    /// Left ground coefficient K4.
    GndCoefLK4 = 0x498,
    /// Right ground coefficient K2.
    GndCoefRK2 = 0x4a1,
    /// Right ground coefficient K4.
    GndCoefRK4 = 0x4a5,
}
/// Number of shadowed registers.
pub const COUNT: usize = Reg::ALL.len();
const _: () = assert!(COUNT <= 64);

/// Oscillator status. Bit 1 stays set after a surge reset.
pub const RCO_MISC2: u16 = 0x015;
/// Oscillator bit that must read clear at least once.
pub const RCO_STUCK: u8 = 1 << 1;
/// Which SBU and AUX switches are closed.
pub const SWITCH_STATUS1: u16 = 0x407;
/// AUX bits of [`SWITCH_STATUS1`].
pub const STATUS_AUX: u8 = 0xcc;
/// Switch revision: 1 is version 2.0.
pub const CHIP_ID1: u16 = 0x439;

/// [`Reg::CpldoCtl2`] value that a reset clears.
pub const SENTINEL: u8 = 0xff;
/// 2K pulldown in the four bias registers.
pub const PULLDOWN: u8 = 1 << 0;
/// Dynamic boost in the two SBU bias registers.
pub const BOOST: u8 = 1 << 3;

/// AUXP and AUXM switches.
pub const EN_AUX: u8 = 0x60;
/// D+ and D- switches.
pub const EN_DATA: u8 = 0x18;
/// Sense, microphone and ground switches.
pub const EN_HEADSET: u8 = 0x07;
/// Every switch, leaving the device enable alone.
pub const EN_ALL: u8 = 0x7f;

/// AUX positions.
pub const SEL_AUX: u8 = 0xc0;
/// D+ and D- positions.
pub const SEL_DATA: u8 = 0x3c;
/// [`SEL_DATA`] position of the USB PHY.
pub const SEL_USB: u8 = 0x14;
/// [`SEL_DATA`] position of the charger.
pub const SEL_CHARGER: u8 = 0x28;

/// Equalizer enable.
pub const EQ_EN: u8 = 1 << 7;
/// Standby request in [`Reg::SsCntl`].
pub const STANDBY: u8 = 1 << 4;
/// Oscillator enable in [`Reg::SsCntl`].
pub const RCO_EN: u8 = 1 << 3;
/// Operating mode in [`Reg::SsCntl`].
pub const MODE: u8 = 0x07;

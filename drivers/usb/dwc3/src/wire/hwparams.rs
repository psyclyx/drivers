//! What the controller says about itself: the IP and revision
//! (`GSNPSID`, `VER_NUMBER`, `VER_TYPE`, `dwc3_core_is_valid()`), the
//! synthesis parameters (`GHWPARAMS0..9`, `dwc3_cache_hwparams()`), and the
//! pure arithmetic Linux derives from them (`dwc3_gadget_setup_nump()`,
//! `dwc3_ref_clk_period()`, `dwc3_check_params()`, `dwc3_has_imod()`).

use usb::wire::ch9::Speed;

use crate::regs::{DWC3_IP, DWC4_IP, DWC31_IP, DWC32_IP};

/// Which Synopsys core (`dwc->ip`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Ip {
    /// DWC_usb3 (`DWC3_IP`, "U3").
    Dwc3,
    /// DWC_usb31 (`DWC31_IP`).
    Dwc31,
    /// DWC_usb32 and DWC_usb4 (`DWC32_IP`, `DWC4_IP`).
    Dwc32,
}

/// `DWC3_REVISION_*`, `DWC31_REVISION_*`, `DWC32_REVISION_*` and
/// `DWC31_VERSIONTYPE_*` (`core.h`). `ANY` is 0 as in Linux.
#[allow(missing_docs)]
pub mod rev {
    pub const ANY: u32 = 0x0;
    pub const DWC3_173A: u32 = 0x5533_173a;
    pub const DWC3_175A: u32 = 0x5533_175a;
    pub const DWC3_180A: u32 = 0x5533_180a;
    pub const DWC3_183A: u32 = 0x5533_183a;
    pub const DWC3_185A: u32 = 0x5533_185a;
    pub const DWC3_187A: u32 = 0x5533_187a;
    pub const DWC3_188A: u32 = 0x5533_188a;
    pub const DWC3_190A: u32 = 0x5533_190a;
    pub const DWC3_194A: u32 = 0x5533_194a;
    pub const DWC3_200A: u32 = 0x5533_200a;
    pub const DWC3_202A: u32 = 0x5533_202a;
    pub const DWC3_210A: u32 = 0x5533_210a;
    pub const DWC3_220A: u32 = 0x5533_220a;
    pub const DWC3_230A: u32 = 0x5533_230a;
    pub const DWC3_240A: u32 = 0x5533_240a;
    pub const DWC3_250A: u32 = 0x5533_250a;
    pub const DWC3_260A: u32 = 0x5533_260a;
    pub const DWC3_270A: u32 = 0x5533_270a;
    pub const DWC3_280A: u32 = 0x5533_280a;
    pub const DWC3_290A: u32 = 0x5533_290a;
    pub const DWC3_300A: u32 = 0x5533_300a;
    pub const DWC3_310A: u32 = 0x5533_310a;
    pub const DWC3_320A: u32 = 0x5533_320a;
    pub const DWC3_330A: u32 = 0x5533_330a;
    pub const DWC31_110A: u32 = 0x3131_302a;
    pub const DWC31_120A: u32 = 0x3132_302a;
    pub const DWC31_160A: u32 = 0x3136_302a;
    pub const DWC31_170A: u32 = 0x3137_302a;
    pub const DWC31_180A: u32 = 0x3138_302a;
    pub const DWC31_190A: u32 = 0x3139_302a;
    pub const DWC31_200A: u32 = 0x3230_302a;
    pub const DWC32_100A: u32 = 0x3130_302a;
    pub const VERSIONTYPE_EA01: u32 = 0x6561_3031;
    pub const VERSIONTYPE_EA06: u32 = 0x6561_3036;
}

/// The core and its revision (`dwc->ip`, `dwc->revision`,
/// `dwc->version_type`), with Linux's `DWC3_VER_*` comparisons.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Version {
    /// Which core.
    pub ip: Ip,
    /// `GSNPSID` for DWC_usb3, `VER_NUMBER` for the others.
    pub revision: u32,
    /// `VER_TYPE` (DWC_usb31/32), 0 for DWC_usb3.
    pub version_type: u32,
}

impl Version {
    /// `dwc3_core_is_valid()`: the IP from `GSNPSID[31:16]`; `None` if it
    /// is not a DesignWare USB3 core. DWC_usb4 is driven as DWC_usb32.
    #[must_use]
    pub const fn identify(snpsid: u32, ver_number: u32, ver_type: u32) -> Option<Self> {
        let ip = match (snpsid >> 16) as u16 {
            DWC3_IP => Ip::Dwc3,
            DWC31_IP => Ip::Dwc31,
            DWC32_IP | DWC4_IP => Ip::Dwc32,
            _ => return None,
        };
        Some(match ip {
            Ip::Dwc3 => Self {
                ip,
                revision: snpsid,
                version_type: 0,
            },
            _ => Self {
                ip,
                revision: ver_number,
                version_type: ver_type,
            },
        })
    }
    /// Does the core need `VER_NUMBER`/`VER_TYPE` read (DWC_usb31/32)?
    #[must_use]
    pub const fn needs_ver_number(snpsid: u32) -> bool {
        matches!((snpsid >> 16) as u16, DWC31_IP | DWC32_IP | DWC4_IP)
    }
    /// `DWC3_IP_IS(ip)`.
    #[must_use]
    pub const fn is_ip(&self, ip: Ip) -> bool {
        self.ip as u8 == ip as u8
    }
    /// `DWC3_VER_IS(ip, rev)`.
    #[must_use]
    pub const fn is(&self, ip: Ip, rev: u32) -> bool {
        self.is_ip(ip) && self.revision == rev
    }
    /// `DWC3_VER_IS_PRIOR(ip, rev)`: that core, older than `rev`.
    #[must_use]
    pub const fn is_prior(&self, ip: Ip, rev: u32) -> bool {
        self.is_ip(ip) && self.revision < rev
    }
    /// `DWC3_VER_IS_WITHIN(ip, from, to)`: that core, `from <= revision <=
    /// to`, where `to == ANY` is unbounded.
    #[must_use]
    pub const fn is_within(&self, ip: Ip, from: u32, to: u32) -> bool {
        self.is_ip(ip) && self.revision >= from && (to == rev::ANY || self.revision <= to)
    }
    /// `DWC3_VER_TYPE_IS_WITHIN(ip, ver, from, to)`.
    #[must_use]
    pub const fn type_is_within(&self, ip: Ip, ver: u32, from: u32, to: u32) -> bool {
        self.is(ip, ver) && self.version_type >= from && (to == rev::ANY || self.version_type <= to)
    }

    /// `dwc3_has_imod()`: interrupt moderation exists on DWC_usb3 3.00a+,
    /// DWC_usb31 1.20a+ and DWC_usb32.
    #[must_use]
    pub const fn has_imod(&self) -> bool {
        self.is_within(Ip::Dwc3, rev::DWC3_300A, rev::ANY)
            || self.is_within(Ip::Dwc31, rev::DWC31_120A, rev::ANY)
            || self.is_ip(Ip::Dwc32)
    }

    /// `dwc3_core_soft_reset()`: DWC_usb31 1.90a+ and DWC_usb32 clear
    /// `DCTL.CSFTRST` only once their clocks are synchronised (polled every
    /// 20 ms, 10 times); the others within a few microseconds (1000 × 1 µs).
    #[must_use]
    pub const fn slow_soft_reset(&self) -> bool {
        self.is_within(Ip::Dwc31, rev::DWC31_190A, rev::ANY) || self.is_ip(Ip::Dwc32)
    }

    /// `dwc3_core_soft_reset()`: DWC_usb31 1.80a and earlier need 50 ms
    /// after `CSFTRST` clears before the PHY domain is touched.
    #[must_use]
    pub const fn needs_phy_sync_delay(&self) -> bool {
        self.is_within(Ip::Dwc31, rev::ANY, rev::DWC31_180A)
    }

    /// `__dwc3_set_mode()`: a role switch resets the core through
    /// `GCTL.CORESOFTRESET` on DWC_usb3 and DWC_usb31 before 1.90a.
    #[must_use]
    pub const fn role_switch_core_reset(&self) -> bool {
        self.is_ip(Ip::Dwc3) || self.is_prior(Ip::Dwc31, rev::DWC31_190A)
    }
}

/// `DWC3_GHWPARAMS0_MODE(n)`: which roles were synthesised.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HwMode {
    /// `DWC3_GHWPARAMS0_MODE_GADGET`: device only.
    Gadget,
    /// `DWC3_GHWPARAMS0_MODE_HOST`: host only.
    Host,
    /// `DWC3_GHWPARAMS0_MODE_DRD` (or 3): dual role.
    Drd,
}

/// `DWC3_GHWPARAMS3_SSPHY_IFC(n)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SsPhy {
    /// `DWC3_GHWPARAMS3_SSPHY_IFC_DIS`.
    Disabled,
    /// `DWC3_GHWPARAMS3_SSPHY_IFC_GEN1`.
    Gen1,
    /// `DWC3_GHWPARAMS3_SSPHY_IFC_GEN2` (DWC_usb31).
    Gen2,
    /// 3: reserved.
    Reserved,
}

/// `DWC3_GHWPARAMS3_HSPHY_IFC(n)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HsPhy {
    /// `DWC3_GHWPARAMS3_HSPHY_IFC_DIS`.
    Disabled,
    /// `DWC3_GHWPARAMS3_HSPHY_IFC_UTMI`.
    Utmi,
    /// `DWC3_GHWPARAMS3_HSPHY_IFC_ULPI`.
    Ulpi,
    /// `DWC3_GHWPARAMS3_HSPHY_IFC_UTMI_ULPI`: either, chosen by
    /// `GUSB2PHYCFG.ULPI_UTMI`.
    UtmiUlpi,
}

/// `DWC3_GHWPARAMS1_EN_PWROPT(n)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PowerOpt {
    /// `DWC3_GHWPARAMS1_EN_PWROPT_NO`.
    None,
    /// `DWC3_GHWPARAMS1_EN_PWROPT_CLK`: clock gating.
    Clock,
    /// `DWC3_GHWPARAMS1_EN_PWROPT_HIB`: hibernation.
    Hibernation,
    /// 3: reserved.
    Reserved,
}

/// `struct dwc3_hwparams`: `GHWPARAMS0..9` as read at attach.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct HwParams(pub [u32; 10]);

pub(crate) const fn dma_fits(limit: u64, addr: u64, len: u32) -> bool {
    addr <= limit && len.saturating_sub(1) as u64 <= limit - addr
}

impl HwParams {
    /// `DWC3_GHWPARAMS0_MODE(n)` (3 is treated as dual role, as Linux's
    /// `default:` does).
    #[must_use]
    pub const fn mode(&self) -> HwMode {
        match self.0[0] & 3 {
            0 => HwMode::Gadget,
            1 => HwMode::Host,
            _ => HwMode::Drd,
        }
    }
    /// `DWC3_GHWPARAMS0_MDWIDTH(n)`: master data bus width in bits.
    #[must_use]
    pub const fn mdwidth0(&self) -> u32 {
        (self.0[0] >> 8) & 0xff
    }
    /// `DWC3_GHWPARAMS0_AWIDTH(n)`: address width in bits.
    #[must_use]
    pub const fn awidth(&self) -> u32 {
        (self.0[0] >> 24) & 0xff
    }
    /// Last address reachable on the master bus. Fall back to the
    /// 32-bit DMA aperture for missing or reserved encodings.
    #[must_use]
    pub const fn dma_limit(&self) -> u64 {
        let width = self.awidth();
        if width >= 32 && width <= 64 {
            u64::MAX >> (64 - width)
        } else {
            u32::MAX as u64
        }
    }

    /// Does a contiguous payload fit the core's address bus?
    #[must_use]
    pub const fn can_dma(&self, addr: u64, len: u32) -> bool {
        dma_fits(self.dma_limit(), addr, len)
    }

    /// `dwc3_mdwidth()`: MDWIDTH in bits, with DWC_usb32's extension bits
    /// from `GHWPARAMS6[9:8]` added as Linux adds them (unshifted).
    #[must_use]
    pub const fn mdwidth(&self, ip: Ip) -> u32 {
        let mut w = self.mdwidth0();
        if matches!(ip, Ip::Dwc32) {
            w += self.0[6] & (0x3 << 8);
        }
        w
    }
    /// `DWC3_GHWPARAMS1_EN_PWROPT(n)`.
    #[must_use]
    pub const fn power_opt(&self) -> PowerOpt {
        match (self.0[1] >> 24) & 3 {
            0 => PowerOpt::None,
            1 => PowerOpt::Clock,
            2 => PowerOpt::Hibernation,
            _ => PowerOpt::Reserved,
        }
    }
    /// `DWC3_NUM_INT(n)`: event buffers / interrupters.
    #[must_use]
    pub const fn num_int(&self) -> u32 {
        (self.0[1] >> 15) & 0x3f
    }
    /// `DWC3_GHWPARAMS3_SSPHY_IFC(n)`.
    #[must_use]
    pub const fn ss_phy(&self) -> SsPhy {
        match self.0[3] & 3 {
            0 => SsPhy::Disabled,
            1 => SsPhy::Gen1,
            2 => SsPhy::Gen2,
            _ => SsPhy::Reserved,
        }
    }
    /// `DWC3_GHWPARAMS3_HSPHY_IFC(n)`.
    #[must_use]
    pub const fn hs_phy(&self) -> HsPhy {
        match (self.0[3] >> 2) & 3 {
            0 => HsPhy::Disabled,
            1 => HsPhy::Utmi,
            2 => HsPhy::Ulpi,
            _ => HsPhy::UtmiUlpi,
        }
    }
    /// `DWC3_NUM_EPS(p)`: physical endpoints.
    #[must_use]
    pub const fn num_eps(&self) -> u32 {
        (self.0[3] >> 12) & 0x3f
    }
    /// `DWC3_NUM_IN_EPS(p)`: IN endpoints (TX FIFOs).
    #[must_use]
    pub const fn num_in_eps(&self) -> u32 {
        (self.0[3] >> 18) & 0x1f
    }
    /// `DWC3_GHWPARAMS4_HIBER_SCRATCHBUFS(n)`.
    #[must_use]
    pub const fn hiber_scratchbufs(&self) -> u32 {
        (self.0[4] >> 13) & 0xf
    }
    /// `DWC3_GHWPARAMS6_EN_FPGA`: an FPGA (simulation board) build.
    #[must_use]
    pub const fn is_fpga(&self) -> bool {
        self.0[6] & (1 << 7) != 0
    }
    /// `DWC3_SPRAM_TYPE(n)` (`GHWPARAMS1` bit 23): one single-port RAM
    /// shared by the RX and TX FIFOs.
    #[must_use]
    pub const fn single_port_ram(&self) -> bool {
        self.0[1] & (1 << 23) != 0
    }
    /// `DWC3_RAM0_DEPTH(n)`.
    #[must_use]
    pub const fn ram0_depth(&self) -> u32 {
        self.0[6] >> 16
    }
    /// `DWC3_GHWPARAMS7_RAM1_DEPTH(n)`.
    #[must_use]
    pub const fn ram1_depth(&self) -> u32 {
        self.0[7] & 0xffff
    }
    /// `DWC3_GHWPARAMS7_RAM2_DEPTH(n)`: RX FIFO RAM depth in MDWIDTH words.
    #[must_use]
    pub const fn ram2_depth(&self) -> u32 {
        self.0[7] >> 16
    }
    /// `DWC3_MST_CAPABLE(p)`: multi-stream transfer (DWC_usb32).
    #[must_use]
    pub const fn mst_capable(&self) -> bool {
        self.0[9] & (1 << 1) != 0
    }
    /// `DWC3_GHWPARAMS9_DEV_TXF_FLUSH_BYPASS`.
    #[must_use]
    pub const fn txf_flush_bypass(&self) -> bool {
        self.0[9] & 1 != 0
    }
}

/// `dwc3_gadget_setup_nump()`: the `DCFG.NUMP` burst budget from the RX
/// FIFO size, `((RAM2_DEPTH * MDWIDTH / 8) - 24 - 16) / 1024`, at most 16.
/// Computed in `u32` with wrap-around as Linux does: a FIFO smaller than
/// 40 bytes wraps to a huge value and so to 16.
#[must_use]
pub const fn nump(ram2_depth: u32, mdwidth: u32) -> u32 {
    let bytes = ram2_depth.wrapping_mul(mdwidth) / 8;
    let n = bytes.wrapping_sub(24).wrapping_sub(16) / 1024;
    if n < 16 { n } else { 16 }
}

/// `NSEC_PER_SEC`.
const NSEC_PER_SEC: u64 = 1_000_000_000;

/// What `dwc3_ref_clk_period()` programs for a reference clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct RefClk {
    /// `GUCTL.REFCLKPER`: the period in ns.
    pub period: u32,
    /// `GFLADJ.REFCLK_FLADJ`: the frame length adjustment in units of 8 ppm.
    pub fladj: u32,
    /// `GFLADJ.240MHZDECR` (the decrement, halved).
    pub decr: u32,
    /// `GFLADJ.240MHZDECR_PLS1` (the halving's remainder).
    pub decr_pls1: bool,
}

impl RefClk {
    /// From a clock rate in Hz (`clk_get_rate(dwc->ref_clk)`), or `None`
    /// for a rate of 0 or above 1 GHz (a period of 0 ns).
    #[must_use]
    pub const fn from_rate(rate: u32) -> Option<Self> {
        if rate == 0 || rate as u64 > NSEC_PER_SEC {
            return None;
        }
        Some(Self::compute(rate, (NSEC_PER_SEC / rate as u64) as u32))
    }
    /// From a period in ns (`snps,ref-clock-period-ns`), or `None` for 0.
    #[must_use]
    pub const fn from_period(period: u32) -> Option<Self> {
        if period == 0 {
            return None;
        }
        Some(Self::compute((NSEC_PER_SEC / period as u64) as u32, period))
    }
    /// `fladj = 125000 * NSEC_PER_SEC / (rate * period) - 125000`;
    /// `decr = 480000000 / rate`, split into the field and `PLS1`.
    const fn compute(rate: u32, period: u32) -> Self {
        let denom = rate as u64 * period as u64;
        let fladj = match (125_000u64 * NSEC_PER_SEC).checked_div(denom) {
            Some(q) => q.wrapping_sub(125_000),
            None => 0,
        };
        let decr = match 480_000_000u32.checked_div(rate) {
            Some(d) => d,
            None => 0,
        };
        Self {
            period,
            // FIELD_MODIFY truncates to the 14-bit field.
            fladj: (fladj as u32) & 0x3fff,
            decr: (decr >> 1) & 0x7f,
            decr_pls1: decr & 1 == 1,
        }
    }
}

/// `enum usb_ssp_rate`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SspRate {
    /// `USB_SSP_GEN_UNKNOWN`.
    Unknown,
    /// `USB_SSP_GEN_2x1`.
    Gen2x1,
    /// `USB_SSP_GEN_1x2`.
    Gen1x2,
    /// `USB_SSP_GEN_2x2`.
    Gen2x2,
}

/// `dwc3_check_params()`: the maximum speed the core will run at, from
/// the requested one (`None` = `USB_SPEED_UNKNOWN`, or an invalid value)
/// and the SuperSpeed PHY interface synthesised; the SSP rate likewise.
/// Linux only warns when a requested speed exceeds the PHY, and keeps it.
#[must_use]
pub const fn max_speed(
    requested: Option<Speed>,
    requested_rate: SspRate,
    ip: Ip,
    ss_phy: SsPhy,
) -> (Speed, SspRate) {
    let speed = match requested {
        Some(s @ (Speed::Full | Speed::High | Speed::Super | Speed::SuperPlus)) => s,
        Some(Speed::Low) | None => match ss_phy {
            SsPhy::Gen2 => Speed::SuperPlus,
            SsPhy::Gen1 => {
                if matches!(ip, Ip::Dwc32) {
                    Speed::SuperPlus
                } else {
                    Speed::Super
                }
            }
            SsPhy::Disabled => Speed::High,
            SsPhy::Reserved => Speed::Super,
        },
    };
    let rate = if matches!(speed, Speed::SuperPlus) {
        match requested_rate {
            SspRate::Gen2x1 | SspRate::Gen1x2 | SspRate::Gen2x2 => requested_rate,
            SspRate::Unknown => match ss_phy {
                SsPhy::Gen2 => {
                    if matches!(ip, Ip::Dwc32) {
                        SspRate::Gen2x2
                    } else {
                        SspRate::Gen2x1
                    }
                }
                SsPhy::Gen1 => {
                    if matches!(ip, Ip::Dwc32) {
                        SspRate::Gen1x2
                    } else {
                        SspRate::Unknown
                    }
                }
                _ => SspRate::Unknown,
            },
        }
    } else {
        requested_rate
    };
    (speed, rate)
}

/// `DWC3_DCFG_*SPEED` for `__dwc3_gadget_set_speed()`: what to program in
/// `DCFG.SPEED` to connect at no more than `speed`. Cores before 2.20a
/// must stay at SuperSpeed (STAR#9000525659, metastability on Run/Stop)
/// unless `dis_metastability` is set.
#[must_use]
pub const fn dcfg_speed(speed: Speed, version: &Version, dis_metastability: bool) -> u32 {
    use crate::regs::{SPEED_FULL, SPEED_HIGH, SPEED_SUPER, SPEED_SUPER_PLUS};
    if version.is_prior(Ip::Dwc3, rev::DWC3_220A) && !dis_metastability {
        return SPEED_SUPER;
    }
    match speed {
        Speed::Full => SPEED_FULL,
        Speed::High => SPEED_HIGH,
        Speed::Super => SPEED_SUPER,
        Speed::SuperPlus | Speed::Low => {
            if version.is_ip(Ip::Dwc3) {
                SPEED_SUPER
            } else {
                SPEED_SUPER_PLUS
            }
        }
    }
}

/// `DSTS.CONNECTSPD` as a speed and the ep0 max packet Linux sets at
/// Connect Done (512 at SuperSpeed and above, 64 below). `None` for a
/// value the databook reserves (Linux leaves the speed unchanged).
#[must_use]
pub const fn connect_speed(connectspd: u32, lanes: u32) -> Option<(Speed, u16)> {
    use crate::regs::{SPEED_FULL, SPEED_HIGH, SPEED_SUPER, SPEED_SUPER_PLUS};
    Some(match connectspd {
        SPEED_SUPER_PLUS => (Speed::SuperPlus, 512),
        SPEED_SUPER => {
            if lanes > 1 {
                (Speed::SuperPlus, 512)
            } else {
                (Speed::Super, 512)
            }
        }
        SPEED_HIGH => (Speed::High, 64),
        SPEED_FULL => (Speed::Full, 64),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn identify() {
        let v = Version::identify(0x5533_330a, 0, 0).unwrap();
        assert_eq!(v.ip, Ip::Dwc3);
        assert!(v.has_imod());
        assert!(!v.is_prior(Ip::Dwc3, rev::DWC3_330A));
        assert!(!v.is_prior(Ip::Dwc31, u32::MAX));
        let v31 = Version::identify(0x3331_0000, rev::DWC31_170A, rev::VERSIONTYPE_EA06).unwrap();
        assert!(v31.is_within(Ip::Dwc31, rev::DWC31_170A, rev::DWC31_180A));
        assert!(v31.needs_phy_sync_delay());
        assert!(!v31.slow_soft_reset());
        assert!(v31.role_switch_core_reset());
        let v4 = Version::identify(0x3430_0000, rev::DWC32_100A, 0).unwrap();
        assert_eq!(v4.ip, Ip::Dwc32);
        assert!(v4.slow_soft_reset() && v4.has_imod() && !v4.role_switch_core_reset());
        assert_eq!(Version::identify(0x1234_0000, 0, 0), None);
        assert!(Version::needs_ver_number(0x3332_0000));
    }

    #[test]
    fn nump_examples() {
        // 4 KiB of RAM2 at 64 bits: (4096*64/8 - 40)/1024 = 31 -> 16.
        assert_eq!(nump(4096, 64), 16);
        // 1029 words of 64 bits: (8232 - 40)/1024 = 8.
        assert_eq!(nump(1029, 64), 8);
        // A FIFO below 40 bytes wraps in u32 as in Linux.
        assert_eq!(nump(1, 64), 16);
    }

    #[test]
    fn ref_clk_19_2_mhz() {
        // 19.2 MHz: period 52 ns, rate*period = 998400000,
        // fladj = 125000e9/998400000 - 125000 = 200, decr = 25 -> 12 + 1.
        let r = RefClk::from_rate(19_200_000).unwrap();
        assert_eq!(r.period, 52);
        assert_eq!(r.fladj, 200);
        assert_eq!((r.decr, r.decr_pls1), (12, true));
        assert_eq!(RefClk::from_period(0), None);
        assert_eq!(RefClk::from_rate(0), None);
    }

    #[test]
    fn check_params() {
        assert_eq!(
            max_speed(None, SspRate::Unknown, Ip::Dwc3, SsPhy::Gen1),
            (Speed::Super, SspRate::Unknown)
        );
        assert_eq!(
            max_speed(None, SspRate::Unknown, Ip::Dwc32, SsPhy::Gen2),
            (Speed::SuperPlus, SspRate::Gen2x2)
        );
        assert_eq!(
            max_speed(None, SspRate::Unknown, Ip::Dwc3, SsPhy::Disabled),
            (Speed::High, SspRate::Unknown)
        );
        assert_eq!(
            max_speed(Some(Speed::High), SspRate::Unknown, Ip::Dwc3, SsPhy::Gen1).0,
            Speed::High
        );
    }

    proptest! {
        #[test]
        fn nump_at_most_16(ram2: u32, md: u32) {
            prop_assert!(nump(ram2, md) <= 16);
        }

        #[test]
        fn ref_clk_fields_fit(rate in 1u32..=1_000_000_000) {
            let r = RefClk::from_rate(rate).unwrap();
            prop_assert!(r.fladj < (1 << 14) && r.decr < (1 << 7));
            prop_assert!(r.period >= 1);
        }

        #[test]
        fn within_and_prior_agree(rev_: u32, from: u32) {
            let v = Version { ip: Ip::Dwc3, revision: rev_, version_type: 0 };
            prop_assert_eq!(v.is_within(Ip::Dwc3, from, rev::ANY), !v.is_prior(Ip::Dwc3, from));
            prop_assert!(!v.is_within(Ip::Dwc31, rev::ANY, rev::ANY));
        }
    }
}

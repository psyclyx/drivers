//! Command-mode pacing by the tear checker of INTF1.
//! linux: sde_encoder_phys_cmd_tearcheck_config, sde_hw_intf_setup_te_config.
use crate::{
    Error, Fault, Invalid, Result, Unsupported, read,
    regs::{
        INTF_CONFIG2, INTF_MUX, INTF_TEAR_AUTOREFRESH_CONFIG, INTF_TEAR_MDP_VSYNC_SEL,
        INTF_TEAR_RD_PTR_IRQ, INTF_TEAR_START_POS, INTF_TEAR_SYNC_CONFIG_HEIGHT,
        INTF_TEAR_SYNC_CONFIG_VSYNC, INTF_TEAR_SYNC_THRESH, INTF_TEAR_SYNC_THRESH_EXT,
        INTF_TEAR_SYNC_WRCOUNT, INTF_TEAR_SYNC_WRCOUNT_EXT, INTF_TEAR_TEAR_CHECK_EN,
        INTF_TEAR_TEAR_DETECT_CTRL, INTF_TEAR_VSYNC_INIT_VAL, INTF_TEAR_WR_PTR_IRQ,
    },
};
use dsi::{Link, Traffic};
use hw::{Barrier, Fence, Mmio};
use scanout::Rect;

/// Tear input of the sync counter.
pub(crate) const EXTERNAL: u32 = 1 << 20;
const COUNTER: u32 = 1 << 19;

/// Line synchronization of transfers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tear {
    /// Reference clock of the line counter.
    pub clock_hz: u32,
    /// Tear input of the display. linux: qcom,panel-te-source.
    pub source: u8,
    /// Follow the panel instead of the internal counter.
    pub external: bool,
    /// Start threshold in lines.
    pub start: u16,
    /// Continue threshold in lines.
    pub resume: u16,
}
impl Tear {
    /// The primary display on input zero, with Linux's thresholds.
    pub const PANEL: Self = Self {
        clock_hz: 19_200_000,
        source: 0,
        external: true,
        start: 4,
        resume: 4,
    };
}

/// Checked display dimensions and pacing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Visible dimensions.
    pub bounds: Rect,
    /// Nominal refresh rate.
    pub refresh: u32,
    /// Reference clock cycles in one line.
    pub divisor: u32,
}

impl Timing {
    /// Only compressed command-mode links with an even width fit the pair
    /// of mixers.
    pub fn calculate(link: &Link, tear: Tear) -> Result<Self> {
        link.validate()
            .map_err(|_| Error::Invalid(Invalid::Timing))?;
        if link.traffic != Traffic::Command || link.compression.is_none() {
            return Err(Error::Unsupported(Unsupported::Mode));
        }
        let m = link.mode;
        let (w, h) = (u32::from(m.hdisplay), u32::from(m.vdisplay));
        let refresh = m.vrefresh();
        // linux: qcom,sde-mixer-linewidth of 0xa00 for each mixer.
        if w % 2 != 0 || w / 2 > 2560 || h > 0x3fff || refresh == 0 {
            return Err(Error::Invalid(Invalid::Timing));
        }
        let rate = u64::from(m.vtotal) * u64::from(refresh);
        let divisor = u64::from(tear.clock_hz).checked_div(rate).unwrap_or(0);
        if tear.source > 15 || divisor == 0 || divisor >= u64::from(COUNTER) {
            return Err(Error::Invalid(Invalid::Tear));
        }
        Ok(Self {
            bounds: Rect::from_size(w, h),
            refresh,
            divisor: divisor as u32,
        })
    }

    pub(crate) fn program(self, m: &impl Mmio, h: &impl Barrier, t: Tear) -> Result<()> {
        let v = self.bounds.height();
        m.write(INTF_MUX, 0);
        m.write(INTF_TEAR_TEAR_CHECK_EN, 0);
        m.write(INTF_TEAR_AUTOREFRESH_CONFIG, 0);
        // Compressed data, two pixels per clock.
        m.write(INTF_CONFIG2, (1 << 12) | 1);
        m.write(INTF_TEAR_MDP_VSYNC_SEL, u32::from(t.source));
        // The panel's signal stays disconnected until the first frame. An
        // earlier pulse would start a repeat of an unprogrammed frame.
        m.write(INTF_TEAR_SYNC_CONFIG_VSYNC, self.divisor);
        h.fence(Fence::Full);
        m.write(INTF_TEAR_SYNC_CONFIG_HEIGHT, 0xffff_fff0);
        m.write(INTF_TEAR_VSYNC_INIT_VAL, v);
        m.write(INTF_TEAR_RD_PTR_IRQ, v + 1);
        m.write(INTF_TEAR_WR_PTR_IRQ, 1);
        m.write(INTF_TEAR_START_POS, v);
        m.write(INTF_TEAR_TEAR_DETECT_CTRL, v + 20);
        m.write(INTF_TEAR_SYNC_THRESH_EXT, 0);
        m.write(
            INTF_TEAR_SYNC_THRESH,
            u32::from(t.resume) << 16 | u32::from(t.start),
        );
        m.write(INTF_TEAR_SYNC_CONFIG_VSYNC, self.divisor | COUNTER);
        h.fence(Fence::Full);
        let write = v + u32::from(t.start) + 1;
        m.write(INTF_TEAR_SYNC_WRCOUNT_EXT, write >> 16);
        m.write(INTF_TEAR_SYNC_WRCOUNT, write & 0xffff);
        // Checker on, tear detection on.
        m.write(INTF_TEAR_TEAR_CHECK_EN, 9);
        if read(m, INTF_TEAR_TEAR_CHECK_EN)? & 1 == 0
            || read(m, INTF_TEAR_AUTOREFRESH_CONFIG)? >> 31 != 0
            || read(m, INTF_TEAR_MDP_VSYNC_SEL)? & 15 != u32::from(t.source)
            || read(m, INTF_TEAR_SYNC_CONFIG_VSYNC)? & 0x1f_ffff != self.divisor | COUNTER
        {
            return Err(Error::Device(Fault::Trigger));
        }
        Ok(())
    }
}
/// linux: sde_encoder_phys_cmd_disable. The counter of written lines
/// returns to zero with the checker.
pub(crate) fn disable(m: &impl Mmio) -> Result<()> {
    m.write(INTF_TEAR_AUTOREFRESH_CONFIG, 0);
    m.write(INTF_TEAR_TEAR_CHECK_EN, 0);
    if read(m, INTF_TEAR_TEAR_CHECK_EN)? & 1 != 0
        || read(m, INTF_TEAR_AUTOREFRESH_CONFIG)? >> 31 != 0
    {
        return Err(Error::Device(Fault::Trigger));
    }
    Ok(())
}

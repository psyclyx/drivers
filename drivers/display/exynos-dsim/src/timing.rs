//! DSIM mode timing. linux: dsim_calc_underrun, dsim_reg_get_cmd_timer,
//! dsim_reg_set_hperiod and get_comp_dsc_width.
use crate::{Error, Invalid, Result, Unsupported};
use dsi::{Link, Traffic};
const BAD: Error = Error::Invalid(Invalid::Timing);
/// One logical DSI link and the panel timing requirements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mode {
    /// Per-controller geometry and packet mode.
    pub link: Link,
    /// Required idle period before TE.
    pub te_idle_us: u16,
    /// Allowed TE frequency variation in percent.
    pub te_variation: u8,
    /// Minimum command transfer budget in Hz.
    pub min_refresh: u16,
    /// Video timer compensation.
    pub compensation: u32,
    /// Synchronize video timing to the other DSIM.
    pub dual: bool,
}

impl Mode {
    /// Default underrun parameters from _update_config_timing.
    pub const fn new(link: Link) -> Self {
        Self {
            link,
            te_idle_us: 1000,
            te_variation: 1,
            min_refresh: 0,
            compensation: 0,
            dual: false,
        }
    }
    /// Video link with continuous frame generation.
    pub const fn video(self) -> bool {
        !matches!(self.link.traffic, Traffic::Command)
    }
}
/// DSC occupies one 24-bit unit per three bytes, padded to four units
/// at each slice boundary in DSIM (different alignment from DECON).
pub const fn compressed_width(slice: u16) -> u32 {
    (slice as u32).div_ceil(12) * 4
}
/// Encode two register fields after checking their extent.
fn pair(hi: u32, lo: u32) -> Result<u32> {
    if hi > 0xffff || lo > 0xffff {
        return Err(BAD);
    }
    Ok(hi << 16 | lo)
}
/// TE guard and timeout in units of 100 word clocks.
pub fn guard(mbps: u16, hz: u32) -> Result<u32> {
    if hz == 0 || mbps == 0 {
        return Err(BAD);
    }
    let base = u32::from(mbps) * 100;
    pair(base * 95 / hz / 16, base * 110 / hz / 16)
}
/// Compute the LP underrun threshold in units of 100 word clocks.
/// Use wide arithmetic for full-size panels and small refresh rates.
pub fn underrun(mode: Mode, mbps: u16, hz: u32) -> Result<u16> {
    if hz == 0 || mbps == 0 || mode.link.lanes == 0 {
        return Err(BAD);
    }
    let m = mode.link.mode;
    let word = u64::from(mbps) * 62_500;
    let time = 100_000_000_000u64 / (u64::from(hz) * (100 + u64::from(mode.te_variation)));
    let available = time
        .checked_sub(u64::from(mode.te_idle_us) * 1000)
        .ok_or(BAD)?;
    let width = u64::from(m.hdisplay)
        / if mode.link.compression.is_some() {
            3
        } else {
            1
        };
    let lines = u64::from(m.vdisplay);
    let bytes = lines * width * u64::from(mode.link.format.bpp()) / 8 + lines * 7;
    let transfer =
        u128::from(bytes) * 1_000_000_000 / (2 * u128::from(mode.link.lanes) * u128::from(word));
    let spare = u128::from(available).checked_sub(transfer).ok_or(BAD)?;
    let count = (spare * u128::from(word) / 1_000_000_000).div_ceil(100);
    u16::try_from(count).map_err(|_| BAD)
}
/// Validated DSIM register image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Display mode, pixel format, channel and lane options.
    pub config: u32,
    /// Vertical and horizontal link units.
    pub resolution: u32,
    /// Packets per frame.
    pub transfers: u32,
    /// Threshold per line including per-slice alignment.
    pub threshold: u32,
    /// DSC slice count and packet mode.
    pub compression: u32,
    /// Width of each slice.
    pub slices: [u32; 2],
    /// TE control words.
    pub te: [u32; 2],
    /// Low-power reference.
    pub underrun: u16,
    /// Horizontal porch, vertical porch and sync.
    pub porch: [u32; 3],
    /// Video horizontal periods.
    pub period: [u32; 2],
    /// Video compensation and interrupt selection.
    pub video_timer: u32,
}

impl Timing {
    /// Validate the transport rate and derive all frame-dependent fields
    /// without modifying the running configuration.
    pub fn calculate(mode: Mode, mbps: u16) -> Result<Self> {
        let link = mode.link;
        link.validate().map_err(|_| BAD)?;
        if !(80..=2500).contains(&mbps) || mode.compensation > 0xff_ffff {
            return Err(BAD);
        }
        let video = mode.video();
        let rate = if video {
            link.lane_rate()
        } else {
            link.active_rate()
        }
        .map_err(|_| BAD)?;
        if rate > u64::from(mbps) * 1_000_000 {
            return Err(BAD);
        }
        let m = link.mode;
        let w = u32::from(m.hdisplay);
        let height = u32::from(m.vdisplay);
        let mut config = u32::from(link.format.kind()) << 9
            | u32::from(link.channel.index()) << 15
            | u32::from(link.eot) << 7
            | u32::from(link.lanes - 1) << 5
            | ((1 << (link.lanes + 1)) - 1);
        let mut slices = [0; 2];
        let mut compression = 0;
        let mut threshold = w;
        if let Some(c) = link.compression {
            let g = c.geometry;
            let count = u32::from(g.slices().map_err(|_| BAD)?);
            if !matches!(count, 1 | 2 | 4) {
                return Err(Error::Unsupported(Unsupported::Slices));
            }
            config |= 1 << 19;
            compression = u32::from(!video || count > 1) << 3 | count;
            threshold = compressed_width(g.slice_width) * count;
            slices[0] = u32::from(g.slice_width);
            if count > 1 {
                slices[0] |= slices[0] << 16;
            }
            if count == 4 {
                slices[1] = slices[0];
            }
        }
        if height > 8191 || threshold > 8191 || threshold == 0 {
            return Err(BAD);
        }
        let mut t = Self {
            config,
            resolution: height << 16 | threshold,
            transfers: if video {
                w * height / threshold
            } else {
                height
            },
            threshold,
            compression,
            slices,
            te: [0; 2],
            underrun: 0,
            porch: [0; 3],
            period: [0; 2],
            video_timer: 0,
        };
        let hz = m.vrefresh();
        if hz == 0 || t.transfers > 0xf_ffff {
            return Err(BAD);
        }
        if video {
            t.video(mode, mbps, hz)?;
        } else {
            let refresh = hz.max(u32::from(mode.min_refresh));
            t.underrun = underrun(mode, mbps, refresh)?;
            let stable = w * 2 * if compression == 0 { 3 } else { 1 } / 100;
            t.te = [stable, guard(mbps, refresh)?];
        }
        Ok(t)
    }
    fn video(&mut self, mode: Mode, mbps: u16, hz: u32) -> Result<()> {
        let m = mode.link.mode;
        let hfp = u32::from(m.hsync_start - m.hdisplay);
        let hbp = u32::from(m.htotal - m.hsync_end);
        let hsa = u32::from(m.hsync_end - m.hsync_start);
        let vsa = u32::from(m.vsync_end - m.vsync_start);
        if vsa > 255 {
            return Err(BAD);
        }
        self.config |= 1 << 18;
        self.config |= match mode.link.traffic {
            Traffic::Burst => 1 << 26 | 1 << 22,
            Traffic::SyncPulse => 1 << 27,
            Traffic::SyncEvent | Traffic::Command => 0,
        };
        self.porch = [
            pair(hfp, hbp)?,
            pair(
                u32::from(m.vsync_start - m.vdisplay),
                u32::from(m.vtotal - m.vsync_end),
            )?,
            pair(vsa, hsa)?,
        ];
        let width = u32::from(m.hdisplay) / if self.compression != 0 { 3 } else { 1 };
        let pixels = u64::from(width + hfp + hbp + hsa) * u64::from(m.vtotal);
        let vclk = (pixels * u64::from(hz) + 500_000) / 1_000_000;
        if vclk == 0 {
            return Err(BAD);
        }
        let word = (u64::from(mbps) + 8) / 16;
        let period =
            |n: u32| u32::try_from((u64::from(n) * word + vclk / 2) / vclk).map_err(|_| BAD);
        self.period = [
            pair(period(hsa)?, period(width)?)?,
            pair(period(hfp)?, period(hbp)?)?,
        ];
        self.video_timer = mode.compensation << 8 | 2 | u32::from(mode.dual);
        Ok(())
    }
}

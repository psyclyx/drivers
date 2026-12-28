//! One uncompressed RGB stream.
//!
//! linux: dp_ctrl_stream_on, dp_panel_hw_cfg and dp_ctrl_stream_off.
use crate::{
    Controller, Error, Invalid, Link, Request, Result, State, Unit, Unsupported, Wait,
    ctrl::{IDLE_SENT, VIDEO_READY, Vote, change, read},
    regs::{
        DP_ACTIVE_HOR_VER, DP_COMPRESSION_MODE_CTRL, DP_CONFIGURATION_CTRL,
        DP_HSYNC_VSYNC_WIDTH_POLARITY, DP_MAINLINK_READY, DP_MISC1_MISC0, DP_SOFTWARE_MVID,
        DP_SOFTWARE_NVID, DP_START_HOR_VER_FROM_SYNC, DP_STATE_CTRL, DP_TOTAL_HOR_VER, DP_TU,
        DP_VALID_BOUNDARY, DP_VALID_BOUNDARY_2, MMSS_DP_ASYNC_FIFO_CONFIG, MMSS_DP_DSC_DTO,
        MMSS_DP_INTF_CONFIG, MMSS_DP_TIMING_ENGINE_EN,
    },
    unit::clock_ratio,
};
use dp::dpcd as d;
use fb::Mode;
use hw::{Diag, Mmio, Sleep, lifecycle::enter, wait};

/// Bits per color component.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Depth {
    /// 18 bits per pixel.
    Six = 0,
    /// 24 bits per pixel.
    Eight = 1,
    /// 30 bits per pixel.
    Ten = 2,
}
impl Depth {
    /// Bits per pixel.
    #[must_use]
    pub const fn bits(self) -> u8 {
        18 + 6 * self as u8
    }
}
/// Fastest raster clock. linux: qcom,max-pclk-frequency-khz.
pub const CLOCK_MAX: u32 = 675_000;

/// Raster and depth of the stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Video {
    /// Pixel clock, totals and sync edges.
    pub mode: Mode,
    /// Component depth.
    pub depth: Depth,
}
/// Register values of a stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stream {
    /// DP_CONFIGURATION_CTRL.
    pub control: u32,
    /// DP_MISC1_MISC0.
    pub misc: u32,
    /// M and N of the stream clock.
    pub clock: (u32, u32),
    /// Transfer units.
    pub unit: Unit,
    /// Totals, sync start, sync widths and active size.
    pub raster: [u32; 4],
}
impl Video {
    /// Check the raster against a link and derive all register values.
    pub fn stream(self, link: Link) -> Result<Stream> {
        let m = self.mode;
        if m.interlace {
            return Err(Unsupported::Interlace.into());
        }
        // The top bit of each width carries its polarity.
        let widths = [m.hsync_end, m.vsync_end];
        if !m.valid_raster() || m.clock_khz > CLOCK_MAX || widths.iter().any(|w| *w > 0x7fff) {
            return Err(Invalid::Mode.into());
        }
        let bits = self.depth.bits();
        if !link.fits(m.clock_khz, bits) {
            return Err(Invalid::Bandwidth.into());
        }
        let blank = m.htotal - m.hdisplay;
        let unit =
            Unit::calculate(link, m.clock_khz, m.hdisplay, blank, bits).ok_or(Invalid::Mode)?;
        let clock = clock_ratio(link.rate.symbol_khz(), m.clock_khz).ok_or(Invalid::Mode)?;
        let pair = |h: u16, v: u16| u32::from(v) << 16 | u32::from(h);
        let polarity = u32::from(!m.pvsync) << 31 | u32::from(!m.phsync) << 15;
        Ok(Stream {
            // Quarter link clock, progressive, synchronous with fixed M.
            // linux: dp_panel_config_ctrl.
            control: 2 << 13
                | (self.depth as u32) << 8
                | u32::from(link.enhanced) << 6
                | (link.lanes as u32 - 1) << 4
                | 7,
            // linux: dp_panel_config_misc.
            misc: (self.depth as u32) << 5 | 1,
            clock,
            unit,
            // linux: dp_panel_config_timing.
            raster: [
                pair(m.htotal, m.vtotal),
                pair(m.htotal - m.hsync_start, m.vtotal - m.vsync_start),
                pair(m.hsync_end - m.hsync_start, m.vsync_end - m.vsync_start) | polarity,
                pair(m.hdisplay, m.vdisplay),
            ],
        })
    }
}

impl<M: Mmio, P: Mmio> Controller<M, P> {
    // linux: dp_panel_hw_cfg and the dp_catalog_panel_* functions.
    fn program(&self, s: &Stream) -> Result<()> {
        let m = &self.m;
        m.write(DP_CONFIGURATION_CTRL, s.control);
        m.write(MMSS_DP_ASYNC_FIFO_CONFIG, 0);
        change(m, MMSS_DP_TIMING_ENGINE_EN, 0, 1 << 8)?;
        m.write(DP_MISC1_MISC0, s.misc);
        m.write(DP_SOFTWARE_MVID, s.clock.0);
        m.write(DP_SOFTWARE_NVID, s.clock.1);
        m.write(DP_COMPRESSION_MODE_CTRL, 0);
        let [size, valid, blend] = s.unit.registers();
        m.write(DP_VALID_BOUNDARY, valid);
        m.write(DP_TU, size);
        m.write(DP_VALID_BOUNDARY_2, blend);
        let [total, start, sync, size] = s.raster;
        m.write(DP_TOTAL_HOR_VER, total);
        m.write(DP_START_HOR_VER_FROM_SYNC, start);
        m.write(DP_HSYNC_VSYNC_WIDTH_POLARITY, sync);
        m.write(DP_ACTIVE_HOR_VER, size);
        change(
            m,
            MMSS_DP_INTF_CONFIG,
            1 << 4,
            u32::from(self.cfg.wide) << 4,
        )?;
        // linux: dp_catalog_panel_dsc_cfg and dp_catalog_panel_config_dto.
        change(m, MMSS_DP_DSC_DTO, 3, 0)
    }
    // linux: dp_ctrl_send_video, dp_ctrl_wait4video_ready.
    async fn send(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let m = &self.m;
        let t = &self.cfg.timeouts;
        Self::take_link(m)?;
        m.write(DP_STATE_CTRL, 1 << 7);
        self.event(h, Wait::Video, VIDEO_READY, t.video).await?;
        wait::until(h, Wait::Link, t.link, || match read(m, DP_MAINLINK_READY) {
            Ok(v) if v & 1 == 0 => None,
            r => Some(r.map(|_| ())),
        })
        .await?
    }
    async fn event(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        what: Wait,
        bit: u32,
        bound: hw::Bound,
    ) -> Result<()> {
        wait::until(h, what, bound, || match Self::take_link(&self.m) {
            Ok(v) if v >> bit & 1 == 0 => None,
            r => Some(r.map(|_| ())),
        })
        .await?
    }
    /// Error correction starts with the stream. A sink that does not see it
    /// still shows the picture. linux: dp_ctrl_fec_setup.
    async fn correct(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        for _ in 0..3 {
            self.fec(true)?;
            wait::delay(h, self.cfg.timeouts.fec).await;
            match self.byte(h, d::FEC_STATUS).await {
                Ok(v) if v & 1 != 0 => return Ok(()),
                Err(Error::Gone) => return Err(Error::Gone),
                r => hw::ignore(h, Wait::Fec, r),
            }
        }
        Ok(())
    }
    /// Connect a stream. Start the raster of the display engine when this
    /// returns.
    pub async fn start_video(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
        video: Video,
    ) -> Result<()> {
        if self.state != State::Trained {
            return Err(Invalid::State.into());
        }
        let link = self.trained.ok_or(Invalid::State)?.link;
        let stream = video.stream(link)?;
        enter(h, &mut self.state, State::Configuring);
        self.idle = false;
        let r = async {
            self.pixel = video.mode.clock_khz >> u32::from(self.cfg.wide);
            self.vote(op, Vote::Pixel, true).await?;
            // The link may have dropped since training.
            if !self.status(h).await?.equalized(link.lanes) {
                self.retrain(h).await?;
            }
            self.program(&stream)?;
            self.send(h).await?;
            if link.fec {
                self.correct(h).await?;
            }
            Ok(())
        }
        .await;
        self.video = r.is_ok().then_some(video);
        let next = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        r
    }
    /// Current stream.
    pub const fn video(&self) -> Option<Video> {
        self.video
    }
    /// Check the running link after an attention event and train it again
    /// if needed. Returns whether it was trained. linux:
    /// dp_ctrl_link_maintenance.
    pub async fn maintain(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<bool> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        let link = self.trained.ok_or(Invalid::State)?.link;
        let status = self.status(h).await?;
        if status.equalized(link.lanes) {
            return Ok(false);
        }
        enter(h, &mut self.state, State::Configuring);
        let r = async {
            self.retrain(h).await?;
            self.send(h).await?;
            if link.fec {
                self.correct(h).await?;
            }
            Ok(())
        }
        .await;
        let next = if r.is_ok() {
            State::Running
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        r.map(|()| true)
    }
    /// Return the link to the idle pattern. linux: dp_ctrl_push_idle and
    /// dp_ctrl_stream_off.
    pub(crate) async fn end_stream(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.idle || self.votes.status(Vote::Pixel as u8) == Some(false) {
            return Ok(());
        }
        let m = &self.m;
        Self::take_link(m)?;
        m.write(DP_STATE_CTRL, 1 << 8);
        match self
            .event(h, Wait::Idle, IDLE_SENT, self.cfg.timeouts.idle)
            .await
        {
            Err(Error::Gone) => return Err(Error::Gone),
            // Linux continues without the pattern.
            r => hw::ignore(h, Wait::Idle, r),
        }
        change(m, MMSS_DP_DSC_DTO, !0, 2)?;
        self.video = None;
        self.idle = true;
        Ok(())
    }
    /// End the stream and keep the pixel clock. Then stop the raster of the
    /// display engine, which needs this clock, and call [`Self::stop_video`].
    /// linux: dp_bridge_disable, before the encoder stops.
    pub async fn idle_video(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.end_stream(h).await;
        let next = if r.is_ok() {
            State::Idle
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        r
    }
    /// Return the pixel clock, after ending the stream if it still runs. A
    /// running raster of the display engine loses its clock here.
    /// linux: dp_bridge_post_disable, after the encoder stopped.
    pub async fn stop_video(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        op: &mut impl AsyncFnMut(Request) -> bool,
    ) -> Result<()> {
        if !matches!(self.state, State::Running | State::Idle) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = async {
            self.end_stream(h).await?;
            self.vote(op, Vote::Pixel, false).await
        }
        .await;
        let next = if r.is_ok() {
            State::Trained
        } else {
            State::Failed
        };
        enter(h, &mut self.state, next);
        r
    }
}

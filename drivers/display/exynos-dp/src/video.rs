//! SST timing, information frames and the long-hop power island.
use crate::{
    AudioState, Controller, Invalid, Picture, Product, Result, State, Video, Wait,
    aux::write_words,
    ctrl::{change, verify},
    irq::VIDEO_IRQS,
    regs as r,
    wire::Transport,
};
use hw::{Diag, Mmio, Sleep, lifecycle::enter, wait};

// linux: dp_hw_set_bist_video_config.
fn pattern(m: &impl Mmio, picture: Picture) -> Result<()> {
    let enabled = picture != Picture::Raster;
    let cts = picture as u8 >= Picture::Ramp as u8;
    let index = picture as u32;
    change(m, r::VIDEO_BIST, |v| {
        let mut v = v
            .without(r::Bist::CTS_ENABLE)
            .without(r::Bist::ENABLE)
            .without(r::Bist::WIDTH);
        if cts {
            v = v
                .with(r::Bist::CTS, index - Picture::Ramp as u32)
                .with(r::Bist::CTS_ENABLE, 1);
        } else if enabled {
            v = v
                .with(r::Bist::KIND, index - Picture::Bars as u32)
                .with(r::Bist::ENABLE, 1);
        }
        v
    })
}
// linux: dp_hw_set_video_config. Sync width follows from total,
// active count and both porches. All subtractions validated by transport.
fn timing(m: &impl Mmio, v: Video, t: Transport, fec: bool) -> Result<()> {
    let mode = v.mode;
    let force = u32::from(v.picture != Picture::Raster);
    change(m, r::VIDEO_CONTROL, |x| {
        x.with(r::Video::LIMITED, u32::from(v.limited()))
            .with(r::Video::BPC, v.depth as u32)
            .without(r::Video::COLOR)
            .with(r::Video::VSYNC, u32::from(!mode.pvsync))
            .with(r::Video::HSYNC, u32::from(!mode.phsync))
            .with(r::Video::FORCE_ENABLE, force)
            .with(r::Video::FORCE_VALID, force)
    })?;
    for (reg, val) in [
        (r::HTOTAL, mode.htotal),
        (r::VTOTAL, mode.vtotal),
        (r::HFRONT, mode.hsync_start - mode.hdisplay),
        (r::HBACK, mode.htotal - mode.hsync_end),
        (r::HACTIVE, mode.hdisplay),
        (r::VFRONT, mode.vsync_start - mode.vdisplay),
        (r::VBACK, mode.vtotal - mode.vsync_end),
        (r::VACTIVE, mode.vdisplay),
    ] {
        m.write(reg, val.into());
    }
    let [pixel, ls] = t.mn;
    m.write(r::MVID_MASTER, pixel / 4);
    m.write(r::NVID_MASTER, ls);
    m.write(r::MVID, pixel);
    m.write(r::NVID, ls);
    for (reg, val) in [
        (r::ACTIVE_INTEGER, t.whole),
        (r::ACTIVE_FRACTION, t.fraction),
        (r::ACTIVE_THRESHOLD, t.threshold),
        (r::ACTIVE_SELECT, 1),
    ] {
        m.write(reg.at(usize::from(fec), 16), val);
    }
    m.write(r::VIDEO_TIMING, 1);
    change(m, r::MAIN, |x| x.without(r::Stream::VIDEO_MODE))?;
    pattern(m, v.picture)
}
fn infoframes(m: &impl Mmio, v: Video, product: Option<Product>) -> Result<()> {
    write_words(m, r::AVI_PACKET, &v.avi());
    if let Some(p) = product {
        m.write(r::SPD_TYPE, 0x83);
        write_words(m, r::SPD_PACKET, &p.packet());
    }
    let spd = u32::from(product.is_some());
    change(m, r::INFO_UPDATE, |x| {
        x.with(r::Update::AVI, 1).with(r::Update::SPD, spd)
    })?;
    change(m, r::INFO_SEND, |x| {
        x.with(r::SendFrame::AVI, 1).with(r::SendFrame::SPD, spd)
    })
}

impl<M: Mmio> Controller<M> {
    async fn enable_video(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        v: Video,
        t: Transport,
        fec: bool,
        product: Option<Product>,
    ) -> Result<()> {
        let m = &self.m;
        if let Some(when) = self.disabled {
            // linux: dp_enable MIN_MODE_SWITCH_INTERVAL_US.
            wait::delay(
                h,
                self.cfg.timeouts.mode.saturating_sub(h.now().since(when)),
            )
            .await;
        }
        timing(m, v, t, fec)?;
        infoframes(m, v, product)?;
        change(m, r::FUNCTION, |x| x.with(r::Function::LH_POWER, 1))?;
        wait::bit(
            h,
            Wait::LongHop,
            m,
            r::FUNCTION,
            r::Function::LH_STATUS,
            true,
            self.cfg.timeouts.longhop,
        )
        .await?;
        m.write(r::VIDEO_IRQ, r::VideoIrq(VIDEO_IRQS));
        m.write(r::VIDEO_MASK, VIDEO_IRQS);
        m.write(r::VIDEO_ENABLE, 1);
        verify(m, r::VIDEO_ENABLE, 1, 1)
    }
    fn disable_video(&self) -> Result<()> {
        let m = &self.m;
        m.write(r::VIDEO_ENABLE, 0);
        m.write(r::VIDEO_MASK, 0);
        change(m, r::FUNCTION, |v| v.without(r::Function::LH_POWER))?;
        change(m, r::INFO_SEND, |v| {
            v.without(r::SendFrame::AVI).without(r::SendFrame::SPD)
        })?;
        m.write(r::VIDEO_TIMING, 0);
        verify(m, r::VIDEO_ENABLE, 1, 0)
    }
    /// Program a complete stream and start scanning. Callers choose
    /// mode, refresh policy and any product description supplied to the sink.
    pub async fn video(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        v: Video,
        product: Option<Product>,
    ) -> Result<()> {
        if self.state != State::Trained || self.testing {
            return Err(Invalid::State.into());
        }
        let link = self.trained.ok_or(Invalid::State)?.link;
        let t = v.transport(link)?;
        enter(h, &mut self.state, State::Configuring);
        let result = self.enable_video(h, v, t, link.fec, product).await;
        let state = match result {
            Ok(()) => {
                self.generation = self.generation.wrapping_add(1);
                State::Running
            }
            Err(crate::Error::Gone) => State::Failed,
            Err(_) => {
                // linux: dp_hw_stop after an unsuccessful video start.
                let cleanup = self.disable_video();
                self.disabled = Some(h.now());
                let ok = cleanup.is_ok();
                hw::ignore(h, Wait::Release, cleanup);
                if ok { State::Trained } else { State::Failed }
            }
        };
        enter(h, &mut self.state, state);
        result
    }
    /// Disable the active stream, retaining AUX and main-link training.
    pub fn stop_video(&mut self, h: &(impl hw::Clock + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Running || self.audio != AudioState::Idle || self.cipher.is_some() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.disable_video();
        self.disabled = Some(h.now());
        enter(
            h,
            &mut self.state,
            if r.is_ok() {
                State::Trained
            } else {
                State::Failed
            },
        );
        r
    }
}

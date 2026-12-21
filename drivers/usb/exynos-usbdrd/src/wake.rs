//! High-speed and SuperSpeed remote wake assistance (ReWA).
//! linux: `exynos-usb-blkcon.c` and `phy-exynos-usbdrd-eusb.c`.
use crate::{
    Controller, Error, Fault, Invalid, Mux, Result, State, Wait,
    ctrl::{latch, read},
    regs::blk as b,
};
use hw::{
    Diag, Mmio, Sleep,
    lifecycle::enter,
    wait::{self, Paced, delay},
};

/// Wake source selection. SuperSpeed can optionally overlap LFPS bursts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Wake {
    /// Monitor the HS port in retention.
    pub hs: bool,
    /// Enable U3 wake assist and optionally LFPS overlap.
    pub u3: Option<bool>,
}
impl Wake {
    pub(crate) const fn selected(self, line: Line) -> bool {
        match line {
            Line::Wake | Line::Connection => self.hs,
            Line::SuperSpeed => self.u3.is_some(),
        }
    }
    /// No active wake sources.
    pub const NONE: Self = Self {
        hs: false,
        u3: None,
    };
}
/// A physical interrupt line. Both HS sources use the same retention handshake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    /// High-speed remote wake.
    Wake,
    /// Connection change while in retention.
    Connection,
    /// LFPS wake.
    SuperSpeed,
}
/// Snapshot from the hard interrupt side.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Irq {
    /// Interrupt identity.
    pub line: Line,
    /// HS retention events or the U3 control word.
    pub raw: u32,
}
/// A deferred snapshot bound to one suspend interval on this controller.
/// Process it once via [`Controller::on_capture`]. Drain queued snapshots
/// before replacing the device or reusing its interrupt routing.
#[derive(Debug, PartialEq, Eq)]
pub struct Capture {
    irq: Irq,
    cycle: u64,
}
impl Capture {
    /// Raw event before masking the source.
    pub const fn irq(&self) -> Irq {
        self.irq
    }
}
/// Owner-side interpretation of a wake event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wakeup {
    /// A high-speed wake request.
    HighSpeed,
    /// A likely disconnect.
    Disconnect,
    /// A superspeed wake request.
    SuperSpeed,
}
/// Hard-interrupt view of the BLKCON window. Use only between arming
/// wake assistance and masking the external IRQ lines.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    m: M,
    armed: Option<(u64, Wake)>,
}

fn mask(m: &impl Mmio) -> Result<()> {
    latch(m, b::HSREWA_INTR, 0x1111, |v| b::Masks(v.0 | 0x1111))
}
fn disable_u3(m: &impl Mmio) -> Result<()> {
    latch(m, b::U3REWA_CTRL, b::Wake3::U3REWA_BLK_EN.mask(), |v| {
        v.without(b::Wake3::U3REWA_BLK_EN)
    })
}
fn valid(m: &impl Mmio) -> Result<()> {
    mask(m)?;
    latch(m, b::HSREWA_CTL, b::Wake::HS_SYS_VALID.mask(), |v| {
        v.with(b::Wake::HS_SYS_VALID, 1)
    })
}
impl<M: Mmio> IrqHandle<M> {
    /// Capture an enabled line for deferred delivery. Create the handle
    /// after successful suspend and synchronize handlers before resuming.
    /// A handle for an unarmed line fails without accessing registers.
    pub fn capture(&self, line: Line) -> Result<Capture> {
        let (cycle, wake) = self.armed.ok_or(Invalid::State)?;
        if !wake.selected(line) {
            return Err(Invalid::State.into());
        }
        Ok(Capture {
            irq: self.take_irq(line)?,
            cycle,
        })
    }

    /// Silence the indicated dedicated line and request system validity.
    /// The owner completes the timed handoff with [`Controller::on_irq`].
    /// No waits or HAL calls occur in this phase.
    pub fn take_irq(&self, line: Line) -> Result<Irq> {
        let raw = match line {
            Line::SuperSpeed => {
                let raw = read(&self.m, b::U3REWA_CTRL)?.0;
                disable_u3(&self.m)?;
                raw
            }
            Line::Wake | Line::Connection => {
                let raw = read(&self.m, b::HSREWA_INT1_EVNT)?.0;
                valid(&self.m)?;
                raw
            }
        };
        Ok(Irq { line, raw })
    }
}

impl<M: Mmio> Controller<'_, M> {
    /// Obtain a view for the dedicated IRQ vectors. Serialize the two
    /// high-speed vectors with each other. Obtain a new handle on each
    /// successful suspend for [`IrqHandle::capture`].
    pub fn irq_handle(&self) -> IrqHandle<M>
    where
        M: Clone,
    {
        IrqHandle {
            m: self.m.blk.clone(),
            armed: (self.state == State::Suspended).then_some((self.wake_cycle, self.wake)),
        }
    }

    // linux: exynos_usbcon_ready_rewa.
    pub(crate) fn setup_assist(&self) -> Result<()> {
        let m = &self.m.blk;
        latch(m, b::REWA_CTL, b::Rewa::HSREWA_EN.mask(), |v| {
            v.without(b::Rewa::HSREWA_EN)
        })?;
        latch(
            m,
            b::HSREWA_CTL,
            b::Wake::DPDM_MON_SEL.mask() | b::Wake::DIG_BYPASS_CON_EN.mask(),
            |v| {
                v.with(b::Wake::DPDM_MON_SEL, 1)
                    .without(b::Wake::DIG_BYPASS_CON_EN)
            },
        )?;
        m.write(b::HSREWA_REFTO, 0xff00);
        m.write(b::HSREWA_HSTK, 1);
        mask(m)?;
        latch(m, b::HSREWA_INT1_EVNT_MSK, 0x7_0007, |v| v | 0x7_0007)
    }
    // linux: exynos_usbcon_enable_rewa.
    async fn arm_hs(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let m = &self.m.blk;
        latch(m, b::HSREWA_INTR, 0x1111, |v| {
            b::Masks((v.0 & !0x111) | 0x1000)
        })?;
        latch(
            m,
            b::HSREWA_CTL,
            b::Wake::HS_LINK_READY.mask() | b::Wake::HS_SYS_VALID.mask(),
            |v| {
                v.without(b::Wake::HS_LINK_READY)
                    .without(b::Wake::HS_SYS_VALID)
            },
        )?;
        latch(m, b::REWA_CTL, b::Rewa::HSREWA_EN.mask(), |v| {
            v.with(b::Rewa::HSREWA_EN, 1)
        })?;
        let mut poll = Paced::start(h, Wait::Retain, self.cfg.timeouts.retention);
        loop {
            let e = read(m, b::HSREWA_INT1_EVNT)?;
            if e.is_set(b::Events::ERR_SUS) {
                return poll.ready(Err(Fault::Active.into()));
            }
            if e.is_set(b::Events::DISCON) {
                return poll.ready(Err(Fault::Disconnect.into()));
            }
            if e.is_set(b::Events::RET_EN) {
                poll.ready(());
                break;
            }
            poll.not_yet(e.0).await?;
        }
        latch(m, b::HSREWA_INT1_EVNT_MSK, 0x7_0007, |v| {
            (v & !0x3_0000) | 0x4_0007
        })?;
        latch(m, b::HSREWA_INTR, 0x1111, |v| {
            v.without(b::Masks::WAKEUP_REQ_MASK)
        })?;
        delay(h, self.cfg.timeouts.arm).await;
        Ok(())
    }

    // linux: exynos_usbcon_u3_rewa_enable.
    fn arm_u3(&self, overlap: bool) -> Result<()> {
        let m = &self.m.blk;
        if overlap {
            m.write(b::U3REWA_LMT_CNT, 0x3_9219);
        }
        latch(m, b::U3REWA_CTRL, 7, |v| {
            v.without(b::Wake3::CHECK_U3)
                .with(b::Wake3::U3REWA_BLK_EN, 1)
                .with(b::Wake3::OVERLAP_LFPS, u32::from(overlap))
        })
    }
    /// Arm requested wake sources after the USB link has suspended.
    /// Enable only the corresponding external interrupts on success.
    pub async fn suspend(&mut self, h: &(impl Sleep + Diag + ?Sized), wake: Wake) -> Result<()> {
        self.running()?;
        if wake == Wake::NONE || (wake.u3.is_some() && !matches!(self.mux, Mux::Usb | Mux::UsbDp)) {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        self.wake = wake;
        let r: Result<()> = async {
            if wake.hs {
                self.arm_hs(h).await?;
            }
            if let Some(overlap) = wake.u3 {
                self.arm_u3(overlap)?;
            }
            Ok(())
        }
        .await;
        if let Err(e) = r {
            let cleanup = self.cancel_assist();
            let state = if cleanup.is_ok() && e != Error::Gone {
                State::Running
            } else {
                State::Failed
            };
            // linux: exynos_usbcon_rewa_cancel. Preserve the failed retention request.
            hw::ignore(h, Wait::Release, cleanup);
            enter(h, &mut self.state, state);
            return Err(e);
        }
        self.wake_cycle = self.wake_cycle.wrapping_add(1);
        enter(h, &mut self.state, State::Suspended);
        Ok(())
    }
    async fn restored(&self, h: &(impl Sleep + Diag + ?Sized)) -> Result<Wakeup> {
        let mut poll = Paced::start(h, Wait::Restore, self.cfg.timeouts.retention);
        loop {
            let e = read(&self.m.blk, b::HSREWA_INT1_EVNT)?;
            if e.is_set(b::Events::DISCON) {
                return poll.ready(Ok(Wakeup::Disconnect));
            }
            if e.is_set(b::Events::RET_DIS) {
                return poll.ready(Ok(Wakeup::HighSpeed));
            }
            poll.not_yet(e.0).await?;
        }
    }
    /// Complete deferred work on the same controller. A snapshot from
    /// another suspend interval is discarded without accessing the PHY.
    pub async fn on_capture(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        capture: Capture,
    ) -> Result<Option<Wakeup>> {
        if self.state != State::Suspended || capture.cycle != self.wake_cycle {
            return Ok(None);
        }
        self.on_irq(h, capture.irq).await.map(Some)
    }

    /// Complete an IRQ snapshot after the system clocks are available.
    /// Use raw snapshots only during the same serialized suspend interval.
    /// Restore the consumer clocks and call [`Self::resume`] to return
    /// control to the link. Also handles a disconnect during wake.
    pub async fn on_irq(&mut self, h: &(impl Sleep + Diag + ?Sized), irq: Irq) -> Result<Wakeup> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        match irq.line {
            Line::SuperSpeed if self.wake.u3.is_some() => Ok(Wakeup::SuperSpeed),
            Line::Connection | Line::Wake if self.wake.hs => {
                if b::Events(irq.raw).is_set(b::Events::DISCON) {
                    return Ok(Wakeup::Disconnect);
                }
                self.restored(h).await
            }
            _ => Err(Invalid::State.into()),
        }
    }

    // linux: exynos_usbcon_rewa_req_sys_valid, exynos_usbcon_rewa_disable.
    async fn restore(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        let m = &self.m.blk;
        if self.wake.hs {
            valid(m)?;
            if self.restored(h).await? != Wakeup::Disconnect {
                latch(m, b::HSREWA_CTL, b::Wake::HS_LINK_READY.mask(), |v| {
                    v.with(b::Wake::HS_LINK_READY, 1)
                })?;
                wait::bit(
                    h,
                    Wait::Bypass,
                    m,
                    b::HSREWA_INT1_EVNT,
                    b::Events::BYPASS_DIS,
                    true,
                    self.cfg.timeouts.retention,
                )
                .await?;
                let done = wait::bit(
                    h,
                    Wait::Wake,
                    m,
                    b::HSREWA_CTL,
                    b::Wake::HS_REWA_DONE,
                    true,
                    self.cfg.timeouts.wake,
                )
                .await?;
                if done.is_set(b::Wake::HS_REWA_ERROR) {
                    return Err(Fault::Wake.into());
                }
            }
        }
        self.cancel_assist()
    }
    /// Hand back the link after normal or remote wake. Disable and drain
    /// the external interrupts first.
    pub async fn resume(&mut self, h: &(impl Sleep + Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Configuring);
        let r = self.restore(h).await;
        self.finish(h, r)
    }
    pub(crate) fn cancel_assist(&mut self) -> Result<()> {
        let m = &self.m.blk;
        if self.wake.hs {
            mask(m)?;
            latch(m, b::REWA_CTL, b::Rewa::HSREWA_EN.mask(), |v| {
                v.without(b::Rewa::HSREWA_EN)
            })?;
        }
        if self.wake.u3.is_some() {
            disable_u3(m)?;
        }
        self.wake = Wake::NONE;
        Ok(())
    }
    /// Cancel a suspended link's wake assist without waiting for a wake
    /// handshake. Use when system suspend is aborted.
    pub fn cancel_suspend(&mut self, h: &(impl Diag + ?Sized)) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let r = self.cancel_assist();
        self.finish(h, r)
    }
}

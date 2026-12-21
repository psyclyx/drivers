//! Connection startup. Keep the command and its PHY guard across
//! cancellation. The SETUP TRB must stay pinned after publication.
//! linux: dwc3_gadget_soft_connect, __dwc3_gadget_start,
//! __dwc3_gadget_ep_enable and dwc3_ep0_out_start.
use super::{
    CmdDone, CmdStatus, ConfigAction, DmaBuffer, Ep0, Ep0Phase, EpCmd, EventBuffer, Fault, Gadget,
    GadgetState, Hal, Invalid, LinkState, Mmio, Result, Submitted, TrbType, UsbState, Wait, bit,
    lifecycle, wait,
};
use crate::ctrl::{begin_reset, enable_susphy_checked, finish_reset};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Startup {
    Idle,
    Reset,
    Configure,
    Endpoint(u8),
    Resource(u8),
    Setup,
    Drain(u8),
    Abort,
}
impl Startup {
    const fn endpoint(self) -> Option<u8> {
        match self {
            Self::Idle | Self::Reset | Self::Abort => None,
            Self::Configure | Self::Setup => Some(0),
            Self::Endpoint(n) | Self::Resource(n) | Self::Drain(n) => Some(n),
        }
    }

    pub(super) const fn cancelling(self) -> bool {
        matches!(self, Self::Drain(_) | Self::Abort)
    }
}

impl<M: Mmio, D: DmaBuffer> Gadget<M, D> {
    /// A connect, reconnect or its cancellation still owns the event
    /// and EP0 mappings. Resume the same operation or disconnect.
    #[must_use]
    pub const fn starting(&self) -> bool {
        !matches!(self.startup, Startup::Idle) || matches!(self.transition, Some(true))
    }

    pub(super) fn same_ring<M2: Mmio, D2: DmaBuffer>(
        &self,
        ev: &EventBuffer<M2, D2>,
    ) -> Result<()> {
        if self.event_dma.is_some_and(|d| d != ev.segment()) {
            return Err(Invalid::DmaRange.into());
        }
        Ok(())
    }

    // Completed startup commands are consumed only by their owner. On
    // timeout retain the in-flight command until disconnect or isolation.
    async fn startup_done(&mut self, h: &(impl Hal + ?Sized), ep: u8) -> Result<CmdDone> {
        let bound = self.t().ep_cmd;
        let done = wait::until(h, Wait::EpCommand(ep), bound, || self.collect(ep)).await??;
        if done.status != CmdStatus::Ok {
            return Err(Fault::Command {
                ep,
                status: done.status,
            }
            .into());
        }
        Ok(done)
    }

    fn start_step(&mut self, h: &(impl Hal + ?Sized), ep: u8) -> Result<()> {
        if self.outstanding & bit(ep) != 0 {
            return Ok(());
        }
        let cmd = match self.startup {
            Startup::Configure => EpCmd::StartConfig { resource: 0 },
            Startup::Endpoint(n) => self.ep0_config(n, ConfigAction::Init),
            Startup::Resource(_) => EpCmd::SetTransferResource,
            Startup::Setup => {
                let trb = self.ep0_trb_addr();
                self.ep0_prepare_trb(h, 0, trb, 8, TrbType::ControlSetup, false);
                EpCmd::StartTransfer { trb, param: 0 }
            }
            _ => return Err(Invalid::WrongRole.into()),
        };
        if self.publish(h, ep, cmd)? != Submitted::Pending {
            return Err(Fault::Protocol.into());
        }
        Ok(())
    }

    fn advance_start(&mut self, done: CmdDone) -> Result<bool> {
        self.startup = match self.startup {
            Startup::Configure => {
                self.allocated = 0;
                self.enabled = 0;
                self.ep0 = Ep0::new();
                Startup::Endpoint(0)
            }
            Startup::Endpoint(n) => Startup::Resource(n),
            Startup::Resource(n) => {
                self.allocated |= bit(n);
                self.enable_control(n)?;
                if n == 0 {
                    Startup::Endpoint(1)
                } else {
                    self.ep0.phase = Ep0Phase::Setup;
                    self.link = LinkState::SsDisabled;
                    Startup::Setup
                }
            }
            Startup::Setup => {
                self.control_started(0, done.resource);
                return Ok(true);
            }
            _ => return Err(Invalid::WrongRole.into()),
        };
        Ok(false)
    }

    pub(super) async fn connect_inner<H, M2, D2>(
        &mut self,
        h: &H,
        ev: &mut EventBuffer<M2, D2>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        if self.startup == Startup::Idle {
            self.event_dma = Some(ev.segment());
            begin_reset(&self.regs)?;
            self.startup = Startup::Reset;
        }
        if self.startup == Startup::Reset {
            finish_reset(h, &self.regs, self.v(), self.t()).await?;
            ev.program()?;
            self.prepare_start()?;
            self.startup = Startup::Configure;
        }
        loop {
            let ep = self.startup.endpoint().ok_or(Invalid::WrongRole)?;
            self.start_step(h, ep)?;
            let done = self.startup_done(h, ep).await?;
            if self.advance_start(done)? {
                break;
            }
        }
        self.enable_irq()?;
        enable_susphy_checked(
            &self.regs,
            self.q(),
            self.info.usb2_ports,
            self.info.usb3_ports,
            true,
        )?;
        self.run(h).await
    }

    /// Cancel before RUN_STOP. First drain a command already on the
    /// device. The reset releases any transfer resource still referring
    /// to the SETUP TRB, including a just-completed Start Transfer.
    pub(super) async fn abort_start<H, M2, D2>(
        &mut self,
        h: &H,
        ev: &mut EventBuffer<M2, D2>,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M2: Mmio,
        D2: DmaBuffer,
    {
        if let Some(ep) = self.startup.endpoint() {
            self.startup = Startup::Drain(ep);
            if self.outstanding & bit(ep) != 0 {
                self.startup_done(h, ep).await?;
            }
            begin_reset(&self.regs)?;
        }
        self.startup = Startup::Abort;
        finish_reset(h, &self.regs, self.v(), self.t()).await?;
        ev.cleanup()?;
        self.startup = Startup::Idle;
        self.event_dma = None;
        self.ep0 = Ep0::new();
        self.enabled = 0;
        self.allocated = 0;
        self.link = LinkState::SsDisabled;
        self.usb = UsbState::NotAttached;
        self.saved_pullup = None;
        lifecycle::enter(h, &mut self.state, GadgetState::Disconnected);
        Ok(())
    }
}

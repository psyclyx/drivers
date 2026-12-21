//! Host-side link policy and endpoint suspend ordering.
use super::{Command, DeviceHandle, TransferError, XhciHost, xerr};
use crate::{
    Error, Invalid, Resume, SavedState, SuspendedPorts, Wait,
    lpm::{Usb2Lpm, Usb3Plan},
    wire::context::{EpState, InputControlContext},
};
use hw::{Barrier, DmaBuffer, Hal, Mmio};

#[derive(Debug)]
pub(super) struct Power<const SLOTS: usize> {
    pub(super) held: bool,
    registers: SavedState<1>,
    ports: SuspendedPorts,
    stopped: [u32; SLOTS],
}
impl<const SLOTS: usize> Power<SLOTS> {
    pub(super) fn new() -> Self {
        Self {
            held: false,
            registers: SavedState::empty(),
            ports: SuspendedPorts::default(),
            stopped: [0; SLOTS],
        }
    }
}

impl<M: Mmio, D: DmaBuffer, const SLOTS: usize, const EPS: usize, const Q: usize>
    XhciHost<M, D, SLOTS, EPS, Q>
{
    pub(super) fn running(&self) -> Result<(), TransferError> {
        if self.intr.removed() {
            return Err(TransferError::ControllerGone);
        }
        if self.power.held || self.requires_reset() {
            Err(TransferError::Busy)
        } else {
            Ok(())
        }
    }

    /// The controller is suspended or requires recovery. Its data path
    /// is blocked and the interrupt owner must leave its registers alone.
    #[must_use]
    pub const fn suspended(&self) -> bool {
        self.power.held
    }

    // linux: xhci-hub.c xhci_stop_device(). Stop EP0 last. Remember
    // exactly which endpoints changed state for partial rollback.
    async fn quiesce<H: Hal>(&mut self, h: &H) -> crate::Result<()> {
        for i in 0..SLOTS {
            let id = self.slots[i].id;
            if id == 0 {
                continue;
            }
            let mut mask = 1u32 << 1;
            for e in &self.slots[i].eps {
                if e.address != 0 {
                    mask |= 1u32 << e.dci;
                }
            }
            while mask != 0 {
                let dci = mask.ilog2() as u8;
                mask &= !(1u32 << dci);
                if self.slots[i].out.endpoint(dci).ep_state == EpState::Running {
                    self.command(
                        h,
                        Command::StopEndpoint {
                            slot_id: id,
                            ep_id: dci,
                            suspend: true,
                        },
                    )
                    .await?;
                    self.power.stopped[i] |= 1u32 << dci;
                }
            }
        }
        Ok(())
    }

    // linux: xhci_ring_device(). Never ring a device that disappeared.
    fn restart(&mut self, h: &impl Barrier, active: Option<crate::PortSet>) -> crate::Result<()> {
        // The event ring can remain unserviced across CSS/CRS. Sample
        // the root once for the whole subtree before any doorbell. A
        // replacement at the same speed can already be enabled in U0.
        let mut checked = crate::PortSet::default();
        let mut lost = crate::PortSet::default();
        for slot in &self.slots {
            let port = slot.context.root_hub_port;
            if slot.id != 0 && !checked.contains(port) {
                let status = self.ctrl.port(port).checked()?;
                checked.insert(port);
                if !status.retains_slot() {
                    lost.insert(port);
                }
            }
        }
        for (slot, stopped) in self.slots.iter_mut().zip(&mut self.power.stopped) {
            let mask = core::mem::take(stopped);
            if slot.id == 0 {
                continue;
            }
            let port = slot.context.root_hub_port;
            if lost.contains(port) {
                slot.disconnected = true;
                if port < 64 {
                    self.inbox.port_changes |= 1 << port;
                }
                continue;
            }
            if active.is_some_and(|set| !set.contains(port)) {
                continue;
            }
            for e in &slot.eps {
                if e.address != 0 && mask & (1u32 << e.dci) != 0 {
                    for stream in u16::from(e.streams != 0)..=e.streams {
                        self.ctrl.doorbells().ring(h, slot.id, e.dci, stream);
                    }
                }
            }
            if mask & 2 != 0 {
                self.ctrl.doorbells().ring(h, slot.id, 1, 0);
            }
        }
        // Flush the posted doorbells before allowing new submissions.
        // A failed readback keeps the host blocked until reset.
        self.ctrl.check_running()
    }

    /// Suspend an idle USB host with the primary interrupter only.
    /// Reclaim all externally produced rings and secondary interrupters,
    /// and drain transfers and completions first. The callback chooses
    /// the wake policy per physical port. After cancellation or a failure
    /// that leaves [`Self::suspended`] set, reset and rebuild the host.
    pub async fn suspend<H: Hal>(
        &mut self,
        h: &H,
        wake: impl FnMut(u8) -> bool,
    ) -> crate::Result<()> {
        if self.power.held
            || self.requires_reset()
            || self.inbox.queued != 0
            || self.commands.outstanding() != 0
            || self.slots.iter().any(|slot| {
                slot.id != 0
                    && (slot.disconnected
                        || slot.ep0.in_flight() != 0
                        || slot.eps.iter().any(|e| e.lent)
                        || slot.rings.iter().any(|r| r.in_flight() != 0))
            })
        {
            return Err(Invalid::Busy.into());
        }
        self.power.held = true;
        if let Err(e) = self.quiesce(h).await {
            if !matches!(e, Error::Gone) && !self.requires_reset() {
                self.restart(h, None)?;
                self.power.held = false;
            }
            return Err(e);
        }
        if let Err(e) = self
            .ctrl
            .suspend_ports(h, &mut self.power.ports, wake)
            .await
        {
            if !matches!(e, Error::Gone) {
                let result = self.ctrl.resume_ports(h, &mut self.power.ports).await;
                if result.is_ok() {
                    self.restart(h, None)?;
                    self.power.held = false;
                }
                // linux: xhci_bus_resume(). Preserve the original failure.
                hw::ignore(h, Wait::U0, result.map(drop));
            }
            return Err(e);
        }
        self.ctrl
            .suspend(h, &mut self.commands, &mut self.power.registers)
            .await
    }

    /// Resume this host and restart stopped endpoints on surviving links.
    /// A disconnected or replaced root device and all descendants
    /// report `Disconnected` until disabled, even after clearing CSC.
    /// Release the old subtree from the leaves up before re-enumeration.
    /// [`Resume::Reset`] leaves the host halted and its data path blocked.
    /// Recover its memory with [`Self::into_parts`] and re-enumerate.
    pub async fn resume<H: Hal>(&mut self, h: &H, power_lost: bool) -> crate::Result<Resume> {
        let status = self
            .ctrl
            .resume(h, &mut self.power.registers, power_lost)
            .await?;
        if status == Resume::Retained {
            let active = self.ctrl.resume_ports(h, &mut self.power.ports).await?;
            self.restart(h, Some(active))?;
            self.power.held = false;
        }
        Ok(status)
    }

    // linux: xhci_change_max_exit_latency(). Evaluate just the slot
    // context. Preserve the interrupter target and all endpoint state.
    async fn change_mel<H: Hal>(&mut self, h: &H, i: usize, mel: u16) -> Result<(), TransferError> {
        let s = &mut self.slots[i];
        let mut slot = s.out.slot();
        if slot.max_exit_latency == mel {
            return Ok(());
        }
        slot.max_exit_latency = mel;
        s.input.set_slot(&slot.for_input());
        s.input.set_control(&InputControlContext {
            add_flags: InputControlContext::SLOT_FLAG,
            ..InputControlContext::default()
        });
        let cmd = Command::EvaluateContext {
            input_context: s.input.bus_addr().0,
            slot_id: s.id,
        };
        self.command(h, cmd)
            .await
            .map(drop)
            .map_err(|e| xerr(e, self.ctrl.timeouts().command.limit))
    }

    fn root_device(&self, dev: DeviceHandle) -> Result<(usize, u8), TransferError> {
        let i = self.slot_index(dev)?;
        let s = &self.slots[i];
        if s.context.route_string != 0 || s.out.slot().hub {
            return Err(TransferError::Unsupported);
        }
        Ok((i, s.context.root_hub_port))
    }

    /// Current slot maximum exit latency in microseconds.
    pub fn max_exit_latency(&self, dev: DeviceHandle) -> Result<u16, TransferError> {
        let i = self.slot_index(dev)?;
        Ok(self.slots[i].out.slot().max_exit_latency)
    }

    /// Change L1 policy on an eligible directly attached non-hub device.
    /// The caller checks BOS LPM capability and device policy.
    pub async fn set_usb2_lpm<H: Hal>(
        &mut self,
        h: &H,
        dev: DeviceHandle,
        policy: Option<Usb2Lpm>,
    ) -> Result<(), TransferError> {
        let (i, id) = self.root_device(dev)?;
        let port = self.ctrl.port(id);
        let err = |e| xerr(e, core::time::Duration::ZERO);
        let plan = policy
            .map(|p| port.usb2_plan(dev.0, p))
            .transpose()
            .map_err(err)?;
        port.set_usb2_lpm(h, None).await.map_err(err)?;
        self.change_mel(h, i, plan.map_or(0, crate::lpm::Usb2Plan::max_exit_latency))
            .await?;
        if plan.is_some() {
            self.ctrl
                .port(id)
                .set_usb2_lpm(h, plan)
                .await
                .map_err(err)?;
        }
        Ok(())
    }

    /// Change U1/U2 policy on a direct SuperSpeed link after the USB core
    /// has checked device capabilities and issued SET_SEL. Disable both
    /// timeouts until the slot MEL update succeeds.
    pub async fn set_usb3_lpm<H: Hal>(
        &mut self,
        h: &H,
        dev: DeviceHandle,
        plan: Usb3Plan,
    ) -> Result<(), TransferError> {
        let (i, id) = self.root_device(dev)?;
        let err = |e| xerr(e, core::time::Duration::ZERO);
        self.ctrl
            .port(id)
            .set_usb3_lpm(Usb3Plan::default())
            .map_err(err)?;
        self.change_mel(h, i, plan.max_exit_latency()).await?;
        self.ctrl.port(id).set_usb3_lpm(plan).map_err(err)
    }
}

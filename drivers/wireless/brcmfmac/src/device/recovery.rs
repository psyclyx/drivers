//! Firmware failure detection and ownership after PCI DMA isolation.
//! linux: dhd_prot_process_trapbuf and dhdpcie_checkdied.
use super::{Device, Flow, Mailbox, Packet, Power};
use crate::{
    Command, Download, Error, Fault, Features, Invalid, Result, Shared, State,
    wire::{firmware::POINTER, message::Cursor},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio, PciConfig, Sleep};

impl<M: Mmio, B: DmaBuffer> Device<'_, M, B> {
    pub(super) fn check_trap(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        if let Some(at) = self.layout()?.arena.trap_offset() {
            self.dma.sync_for_cpu(at, 4);
            let indication = Mailbox(self.dma.read_u32_le(at));
            h.fence(Fence::DmaRead);
            if indication.contains(Mailbox::HALT) {
                self.power = Power::Halted;
                self.pending = 0;
                return Err(Fault::Halt.into());
            }
        }
        Ok(())
    }

    /// Check for an unannounced reboot or a halted CPU after an IRQ or
    /// a command timeout. Requires active BAR access. A fatal indication
    /// prevents further submissions. A successful check cannot detect a
    /// hung CPU with intact metadata or a restart with identical records.
    /// A timed-out transfer still owns its DMA mappings.
    pub fn check_firmware(&mut self, h: &(impl Barrier + ?Sized)) -> Result<()> {
        self.poll_ready()?;
        self.check_trap(h)?;
        self.check_retained()
    }

    pub(super) fn check_retained(&mut self) -> Result<()> {
        let result = self.check_shared();
        if result.is_err() {
            self.power = Power::Halted;
            self.pending = 0;
        }
        result
    }

    fn check_shared(&self) -> Result<()> {
        let setup = self.layout()?;
        let shared = &setup.shared;
        self.ctrl.presence()?;
        let read = |addr| self.ctrl.tcm.read32((addr - self.ctrl.window()) as usize);
        let pointer = read(POINTER);
        if pointer == u32::MAX {
            return Err(Error::Gone);
        }
        if pointer != shared.address {
            return Err(Fault::Restart.into());
        }
        let flags = read(pointer);
        if flags == u32::MAX {
            return Err(Error::Gone);
        }
        if Features(flags).intersects(Features::ASSERT | Features::TRAP) {
            return Err(Fault::Halt.into());
        }
        // A same-image restart may republish exactly the same pointer
        // and build. A fresh shared area lacks our host capability words.
        let modes = setup.limits.modes();
        if flags as u8 != shared.version
            || read(pointer + 28) != shared.firmware
            || read(pointer + 84) != setup.host_cap
            || (!modes.is_empty() && read(pointer + 132).to_le_bytes()[1] != modes.0)
        {
            self.ctrl.presence()?;
            return Err(Fault::Restart.into());
        }
        Ok(())
    }

    /// Reclaim uncompleted packet IDs and any unacknowledged command
    /// input. Deliver each remaining ID exactly once. Call only after
    /// [`Self::stop`] or isolated [`Self::release_removed`] **and**
    /// after the host has drained all outstanding PCI transactions.
    /// Reset a retained [`crate::Control`] with
    /// [`crate::Control::reset_stopped`] before restarting firmware.
    pub fn drain_stopped(
        &mut self,
        mut release: impl FnMut(u32, Packet),
    ) -> Result<Option<Command>> {
        if self.ctrl.state != State::Stopped {
            return Err(Invalid::State.into());
        }
        for (i, slot) in self.slots.iter_mut().enumerate() {
            if let Some(packet) = slot.0.take() {
                release(i as u32 + 1, packet);
            }
        }
        let command = self
            .ioctl
            .take()
            .filter(|io| !io.acknowledged)
            .map(|io| io.command);
        self.common = [Cursor::FIRST; 5];
        self.batches = [None; 2];
        self.flows.fill(Flow::EMPTY);
        self.counts = [0; 3];
        self.next = 0;
        self.pending = 0;
        self.power = Power::Active;
        self.art = None;
        self.offloads = crate::Offloads::default();
        self.art_busy = false;
        self.direct = super::station::p2p::Lease::Idle;
        self.ranging = None;
        if let Some(setup) = self.setup.take() {
            let n = setup.arena.bytes();
            self.dma.zero(0, n);
            self.dma.sync_for_device(0, n);
        }
        Ok(command)
    }

    /// Reboot a stopped, drained radio using a fresh firmware download.
    /// The caller restores link and power and prepares PCI BAR mappings
    /// first. Inspect the new limits before [`Self::start`], then rebind
    /// the IRQ and reissue configuration and flow commands. Stop on
    /// cancellation or error before trying another download.
    pub async fn reload(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
        image: &Download<'_>,
    ) -> Result<Shared> {
        if self.ctrl.state != State::Stopped {
            return Err(Invalid::State.into());
        }
        if self.setup.is_some() || self.ioctl.is_some() || self.outstanding().next().is_some() {
            return Err(Invalid::Busy.into());
        }
        self.ctrl.prepare(h, p).await?;
        self.ctrl.boot(h, p, image).await?;
        self.ctrl.shared()
    }
}

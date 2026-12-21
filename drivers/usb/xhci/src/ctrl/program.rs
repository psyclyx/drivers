//! Validate the register and DMA handoff after reset.

use super::{CommandRing, Controller, Dcbaa};
use crate::{
    Error, Fault, Invalid, Result,
    regs::{CONFIG, Config, DCBAAP, Usbsts},
    wire::td::payload_fits,
};
use hw::{Barrier, BusAddr, DmaBuffer, Mmio};

impl<M: Mmio> Controller<M> {
    fn check_direct(&self, BusAddr(base): BusAddr, len: u32) -> Result<()> {
        if !base.is_multiple_of(64) {
            return Err(Invalid::BufferMisaligned { align: 64 }.into());
        }
        if !payload_fits(base, len, self.ac64()) {
            return Err(Invalid::TransferRange { base, len }.into());
        }
        Ok(())
    }

    /// Validate a post-reset handoff, then [program](Self::program) the
    /// controller and flush the writes by reading back the enabled slot
    /// count, DCBAAP and status. CRCR's pointer is not readable. Keep all
    /// resources pinned through a failed readback until halt and reset.
    ///
    /// Requires a fresh or reset command ring and a DCBAA provisioned
    /// for MaxSlots. Checks the address ranges of the ring, DCBAA and
    /// any required scratchpad array. The caller still owns validation
    /// of pages and device contexts referenced by these tables.
    pub fn program_checked<B: Barrier + ?Sized, D: DmaBuffer>(
        &self,
        hal: &B,
        dcbaa: &Dcbaa<D>,
        commands: &CommandRing<D>,
    ) -> Result<()> {
        let (_, status) = self.halted_command()?;
        if status.is_set(Usbsts::HCE) || status.is_set(Usbsts::HSE) {
            return Err(Fault::ControllerError.into());
        }
        let slots = self.capabilities().max_slots();
        if dcbaa.max_slots() < slots {
            return Err(Invalid::SlotId(slots).into());
        }
        let ring = commands.ring();
        if commands.outstanding() != 0 || commands.is_stopped() || ring.index().dequeue() != 0 {
            return Err(Invalid::Busy.into());
        }
        self.check_direct(dcbaa.bus_addr(), 8 * (u32::from(slots) + 1))?;
        let bytes = u32::try_from(ring.buffer().len()).map_err(|_| Invalid::RingGeometry {
            trbs_per_segment: ring.index().per_segment(),
        })?;
        self.check_direct(ring.buffer().bus_addr(), bytes)?;
        let n = self.capabilities().max_scratchpad_buffers();
        if n != 0 {
            let table = dcbaa.get(0);
            if table.0 == 0 {
                return Err(Invalid::BufferTooSmall {
                    need: 8 * n as usize,
                    have: 0,
                }
                .into());
            }
            self.check_direct(table, 8 * n)?;
        }
        self.program(hal, dcbaa, commands);
        let config = self.op().read(CONFIG);
        let addr = self.op().read(DCBAAP);
        if config.0 == u32::MAX || addr == u64::MAX {
            return Err(Error::Gone);
        }
        let status = self.operational()?;
        if !status.is_set(Usbsts::HCH) {
            return Err(Fault::ControllerError.into());
        }
        if config.get(Config::MAX_SLOTS_EN) != u32::from(slots) || addr != dcbaa.bus_addr().0 {
            return Err(Fault::Protocol.into());
        }
        Ok(())
    }
}

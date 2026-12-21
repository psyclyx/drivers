//! BAR1 download and CPU release.
//! linux: `dhd_pcie.c` dhdpcie_download_buffer, dhdpcie_bus_write_vars,
//! dhdpcie_wrt_rnd, dhdpcie_bus_write_fw_signature, dhdpcie_bus_write_flops,
//! __dhdpcie_bus_download_state and dhdpcie_wait_readshared_area_addr.
use crate::{
    Controller, Download, Fault, Invalid, Result, State, Wait,
    ctrl::select,
    regs::config::BAR1_WIN,
    wire::firmware::{self as f, Layout, POINTER, RAM_BASE},
};
use hw::{Diag, Mmio, PciConfig, Sleep, lifecycle::enter, wait::Paced};

impl<M: Mmio> Controller<M> {
    /// Status captured on a signed firmware timeout, if available.
    /// Check before [`Self::stop`] releases the hardware state.
    /// The ROM publishes this diagnostic independently of the IPC
    /// pointer. Never treat an empty status word as authorization.
    #[must_use]
    pub const fn verification(&self) -> Option<f::Verification> {
        self.verification
    }

    /// Program the halted device and wait for the IPC pointer at the
    /// top of RAM. On failure or cancellation call [`Self::stop`].
    pub async fn boot(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
        image: &Download<'_>,
    ) -> Result<u32> {
        if self.state != State::Halted || self.module_pending() {
            return Err(Invalid::State.into());
        }
        let chip = self.detected.ok_or(Invalid::State)?;
        let layout = image.layout(chip.secure)?;
        enter(h, &mut self.state, State::Downloading);
        let result = self.launch(h, p, image, layout).await;
        match result {
            Ok(address) => {
                self.pointer = address;
                enter(h, &mut self.state, State::Ready);
            }
            Err(_) => enter(h, &mut self.state, State::Failed),
        }
        result
    }

    async fn launch(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
        image: &Download<'_>,
        layout: Layout,
    ) -> Result<u32> {
        let chip = self.detected.ok_or(Invalid::State)?;
        self.write(p, RAM_BASE, image.image.firmware, self.cfg.verify)?;
        self.write(p, layout.nvram, image.nvram, true)?;
        self.write(p, POINTER, &layout.token.to_le_bytes(), true)?;
        self.record(p, layout.entropy, image.entropy, 0xfeed_c0de)?;
        if let Some(signed) = layout.signed {
            self.record(
                p,
                signed.signature,
                image.image.signature.ok_or(Invalid::Firmware)?,
                0xfeed_fe51,
            )?;
            self.record(p, signed.status, &[0; f::STATUS_LEN as usize], 0xfeed_fe54)?;
            self.record(p, signed.map, &signed.encode(), 0xfeed_fe53)?;
            self.record(p, signed.end, &[], 0xfeed_0e2d)?;
        } else {
            if chip.quirks.contains(crate::Quirks::NO_SECURITY_STATUS) {
                select(p, BAR1_WIN, 0)?;
                if self.tcm.read32(0) == u32::MAX {
                    self.presence()?;
                    return Err(Invalid::Firmware.into());
                }
            }
            self.write(p, 0, &image.image.firmware[..4], true)?;
        }
        select(p, BAR1_WIN, self.window())?;
        self.presence()?;
        enter(h, &mut self.state, State::Booting);
        self.release_cpu(h, p, &chip.cores.arm).await?;
        let mut wait = Paced::start(h, Wait::Firmware, self.cfg.timeouts.firmware);
        loop {
            let ptr = self.tcm.read32((POINTER - self.window()) as usize);
            if ptr == u32::MAX {
                self.presence()?;
            }
            if ptr != 0 && ptr != layout.token {
                if ptr & 3 != 0 || !(RAM_BASE..POINTER).contains(&ptr) {
                    return Err(Fault::Shared { address: ptr }.into());
                }
                return Ok(wait.ready(ptr));
            }
            if let Err(timeout) = wait.not_yet(ptr).await {
                if let Some(signed) = layout.signed {
                    let report = self.read_verification(p, signed)?;
                    self.verification = Some(report);
                    if report.rejected() {
                        return Err(Fault::Verification {
                            status: report.status,
                            stage: report.stage,
                        }
                        .into());
                    }
                }
                return Err(timeout.into());
            }
        }
    }

    // linux: dhd_pcie.c dhdpcie_read_fwstatus. On success firmware
    // can immediately reuse this memory. On timeout the diagnostic
    // itself may straddle two programmable BAR windows.
    fn read_verification(&self, p: &impl PciConfig, signed: f::Signed) -> Result<f::Verification> {
        let mask = self.cfg.tcm_bytes - 1;
        let mut report = [0; f::STATUS_LEN as usize];
        let mut selected = self.window();
        for (i, word) in report.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            let addr = signed.status() + i as u32 * 4;
            if addr & !mask != selected {
                selected = addr & !mask;
                select(p, BAR1_WIN, selected)?;
            }
            let value = self.tcm.read32((addr & mask) as usize);
            if value == u32::MAX {
                self.presence()?;
            }
            word.copy_from_slice(&value.to_le_bytes());
        }
        if selected != self.window() {
            select(p, BAR1_WIN, self.window())?;
        }
        Ok(f::Verification::decode(&report))
    }

    fn record(&self, p: &impl PciConfig, address: u32, value: &[u8], kind: u32) -> Result<()> {
        let size = (value.len() as u32).next_multiple_of(4);
        let length = if kind == 0xfeed_c0de {
            size
        } else {
            f::checked_length(size as u16)
        };
        self.write(p, address, value, true)?;
        self.write(p, address + size, &length.to_le_bytes(), true)?;
        self.write(p, address + size + 4, &kind.to_le_bytes(), true)
    }

    // Inputs come from the prevalidated layout. Keep each burst
    // entirely in one aperture and round only its final dword.
    fn write(
        &self,
        p: &impl PciConfig,
        mut address: u32,
        mut data: &[u8],
        verify: bool,
    ) -> Result<()> {
        let mask = self.cfg.tcm_bytes - 1;
        while !data.is_empty() {
            select(p, BAR1_WIN, address & !mask)?;
            let start = (address & mask) as usize;
            let n = data.len().min(self.cfg.tcm_bytes as usize - start);
            for (i, chunk) in data[..n].chunks(4).enumerate() {
                let mut bytes = [0; 4];
                bytes[..chunk.len()].copy_from_slice(chunk);
                self.tcm.write32(start + i * 4, u32::from_le_bytes(bytes));
            }
            if verify {
                for (i, chunk) in data[..n].chunks(4).enumerate() {
                    let bytes = self.tcm.read32(start + i * 4).to_le_bytes();
                    if bytes[..chunk.len()] != *chunk {
                        self.presence()?;
                        return Err(Fault::Download {
                            address: address + i as u32 * 4,
                        }
                        .into());
                    }
                }
            }
            address += n as u32;
            data = &data[n..];
        }
        Ok(())
    }
}

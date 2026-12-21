//! PCI and chip lifetime.
//! linux: `dhd_pcie.c` dhdpcie_dongle_attach, dhdpcie_chip_specific_init
//! and dhdpcie_check_reset_sysmem. `siutils.c` si_srpwr_request.
mod cis;
mod power;
use crate::{
    Error, Fault, Invalid, Quirks, Result, Unsupported, Wait, quirks,
    regs::{self as r, config as c},
    wire::{
        firmware::POINTER,
        nci::{self, Core, Directory},
    },
};
use hw::{
    Bound, Diag, Field, Mmio, PciConfig, PciKey, Reg, Register, Sleep,
    lifecycle::enter,
    mmio::Access,
    time::{ms, us},
    wait,
};

/// Bounded hardware operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// WLAN backplane power.
    pub domain: Bound,
    /// Core clock and each reset interface.
    pub reset: Bound,
    /// Shared pointer publication.
    pub firmware: Bound,
    /// Previous mailbox command consumption.
    pub mailbox: Bound,
    /// D3 acknowledgement from firmware.
    pub sleep: Bound,
    /// Command acknowledgement and response.
    pub ioctl: Bound,
    /// Completion DMA marker.
    pub sync: Bound,
}
impl Timeouts {
    /// Hardware transition budgets from the DHD PCIe host.
    pub const LINUX: Self = Self {
        domain: Bound::new(ms(15), us(1)),
        reset: Bound::new(ms(5), us(1)),
        firmware: Bound::new(ms(5000), ms(1)),
        mailbox: Bound::new(ms(1), us(10)),
        // linux: dhd_proto.h DEFAULT_IOCTL_RESP_TIMEOUT
        ioctl: Bound::new(ms(5000), us(100)),
        sync: Bound::new(ms(768), us(100)),
        // linux: Kbuild D3_ACK_RESP_TIMEOUT
        sleep: Bound::new(ms(4000), us(100)),
    };
}

/// Platform inputs. BAR sizes and DMA mask are those *after* PCI and
/// IOMMU configuration. The firmware ring ABI supports 64-bit addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Identity from PCI enumeration.
    pub key: PciKey,
    /// Byte length of the second BAR.
    pub tcm_bytes: u32,
    /// Addressable bus bits for packets and descriptors.
    pub dma_bits: u8,
    /// Read the firmware back after writing it.
    pub verify: bool,
    /// Wait budgets.
    pub timeouts: Timeouts,
}
impl Config {
    /// Match the 4390 and 4394 dual-band parts, including unprogrammed IDs.
    /// linux: `include/bcmdevs.h` BCM4390_CHIP_GRPID and dhdpcie_chipmatch.
    pub fn for_pci(key: PciKey, tcm_bytes: u32) -> Option<Self> {
        quirks::identify(key)?;
        Some(Self {
            key,
            tcm_bytes,
            dma_bits: 64,
            verify: true,
            timeouts: Timeouts::LINUX,
        })
    }
    fn validate(&self) -> Result<()> {
        if Self::for_pci(self.key, self.tcm_bytes).is_none() {
            return Err(Unsupported::Chip.into());
        }
        let t = self.timeouts;
        if self.tcm_bytes < 4096
            || !self.tcm_bytes.is_power_of_two()
            || !(32..=64).contains(&self.dma_bits)
            || [
                t.domain, t.reset, t.firmware, t.mailbox, t.sleep, t.sync, t.ioctl,
            ]
            .iter()
            .any(|b| !b.is_paced())
        {
            return Err(Invalid::Config.into());
        }
        Ok(())
    }
}

/// Live chipcommon and EROM2 discovery.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Detected {
    /// Chip ID.
    pub id: u16,
    /// Silicon revision.
    pub revision: u8,
    /// Silicon and PCIe-revision flags.
    pub quirks: Quirks,
    /// Decoded interconnect.
    pub cores: Directory,
    /// ROM authentication is required for this device.
    pub secure: bool,
    /// Sum of reported banks. The 4390 family overrides this with
    /// [`crate::wire::firmware::RAM_BYTES`].
    pub reported_bytes: u32,
}

/// Progress of the PCIe host and embedded firmware.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum State {
    /// No hardware accesses yet.
    Attached,
    /// Enumeration or core reset.
    Resetting,
    /// Ready for download.
    Halted,
    /// Writing firmware.
    Downloading,
    /// Waiting for IPC.
    Booting,
    /// The shared IPC pointer is available.
    Ready,
    /// Publishing the host layout.
    Configuring,
    /// Accepting messages.
    Running,
    /// Waiting for sleep acknowledgement.
    Suspending,
    /// Firmware is quiescent.
    Suspended,
    /// Restoring host access.
    Resuming,
    /// Recovery or shutdown in progress.
    Stopping,
    /// CPU stopped or device isolated.
    Stopped,
    /// Recovery required.
    Failed,
}

hw::staged! { State {
    Attached=>Attached, Resetting=>Reset, Halted=>Reset, Downloading=>Reset,
    Booting=>Reset, Ready=>Configured, Configuring=>Configured, Running=>Running,
    Suspending=>Running, Suspended=>Stopped, Resuming=>Configured,
    Stopping=>Stopped, Stopped=>Stopped, Failed=>Failed,
} }

#[derive(Clone, Copy)]
struct Windows {
    first: u32,
    second: u32,
    secondary: Option<u32>,
    ram: u32,
    subsystem: u32,
}
impl Windows {
    fn save(p: &impl PciConfig) -> Result<Self> {
        Ok(Self {
            first: config(p, c::BAR0_WIN)?,
            second: config(p, c::BAR0_WIN2)?,
            secondary: None,
            ram: config(p, c::BAR1_WIN)?,
            subsystem: config(p, c::SUBSYSTEM_CONTROL)?,
        })
    }
    fn restore(self, p: &impl PciConfig) -> Result<()> {
        select(p, c::BAR0_WIN, self.first)?;
        select(p, c::BAR0_WIN2, self.second)?;
        if let Some(v) = self.secondary {
            select(p, c::CORE2_WIN, v)?;
        }
        select(p, c::BAR1_WIN, self.ram)?;
        select(p, c::SUBSYSTEM_CONTROL, self.subsystem)
    }
}

/// BAR and PCI configuration owner.
pub struct Controller<M> {
    pub(crate) bar: M,
    pub(crate) tcm: M,
    pub(crate) cfg: Config,
    pub(crate) state: State,
    pub(crate) epoch: u64,
    pub(crate) detected: Option<Detected>,
    pub(crate) pointer: u32,
    pub(crate) verification: Option<crate::wire::firmware::Verification>,
    saved: Option<Windows>,
    retained: Option<(hw::pci::SavedFunction, Windows)>,
    domains: power::Domains,
}

pub(crate) fn read<T: Access + Register>(bar: &impl Mmio, reg: Reg<T>) -> Result<T> {
    let value = bar.read(reg);
    if value.is_all_ones() {
        return Err(Error::Gone);
    }
    Ok(value)
}
fn config(p: &impl PciConfig, offset: u16) -> Result<u32> {
    let value = p.read32(offset);
    if value == u32::MAX {
        return Err(Error::Gone);
    }
    Ok(value)
}
pub(crate) fn select(p: &impl PciConfig, offset: u16, wanted: u32) -> Result<()> {
    p.write32(offset, wanted);
    let got = config(p, offset)?;
    if got != wanted {
        return Err(Fault::Config {
            offset,
            wanted,
            got,
        }
        .into());
    }
    Ok(())
}

// Writing the status half as zeros avoids clearing W1C events.
fn command(p: &impl PciConfig, bus_master: bool) -> Result<()> {
    let old = config(p, 4)? & 0xffff;
    let wanted = (old & !4) | 2 | (u32::from(bus_master) << 2);
    p.write32(4, wanted);
    let got = config(p, 4)? & 0xffff;
    if got != wanted {
        return Err(Fault::Config {
            offset: 4,
            wanted,
            got,
        }
        .into());
    }
    Ok(())
}

impl<M: Mmio> Controller<M> {
    /// Validate the configuration without touching PCI, BAR0 or TCM.
    /// BAR0 must map at least the first 16 KiB.
    pub fn new(bar: M, tcm: M, cfg: Config) -> Result<Self> {
        cfg.validate()?;
        Ok(Self {
            bar,
            tcm,
            cfg,
            state: State::Attached,
            epoch: 0,
            detected: None,
            pointer: 0,
            verification: None,
            saved: None,
            retained: None,
            domains: power::Domains::default(),
        })
    }
    /// Progress of this device.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Result of chip discovery.
    pub const fn detected(&self) -> Option<&Detected> {
        self.detected.as_ref()
    }
    /// Device settings.
    pub const fn config(&self) -> &Config {
        &self.cfg
    }
    /// Mapped RAM base used after firmware starts.
    pub const fn window(&self) -> u32 {
        POINTER & !(self.cfg.tcm_bytes - 1)
    }
    pub(crate) fn presence(&self) -> Result<()> {
        read(&self.bar, r::CHIP_ID).map(|_| ())
    }

    /// Halt the CPU, restore system memory and enable coherent BAR access.
    /// Supply the same PCI function to every method. PCI memory decode
    /// and bus mastering are enabled here after platform isolation.
    pub async fn prepare(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
    ) -> Result<Detected> {
        if !matches!(self.state, State::Attached | State::Stopped) {
            return Err(Invalid::State.into());
        }
        self.epoch = self.epoch.wrapping_add(1);
        enter(h, &mut self.state, State::Resetting);
        let result = self.prepare_inner(h, p).await;
        match result {
            Ok(found) => {
                self.detected = Some(found);
                enter(h, &mut self.state, State::Halted);
            }
            Err(_) => enter(h, &mut self.state, State::Failed),
        }
        result
    }
    async fn prepare_inner(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
    ) -> Result<Detected> {
        let id = config(p, 0)?;
        if id != u32::from(self.cfg.key.id.vendor) | (u32::from(self.cfg.key.id.device) << 16) {
            return Err(Unsupported::Chip.into());
        }
        self.saved = Some(Windows::save(p)?);
        command(p, false)?;
        select(p, c::BAR0_WIN, nci::ENUM_BASE)?;
        let chip = read(&self.bar, r::CHIP_ID)?;
        let id = chip.get(r::Chip::ID) as u16;
        let revision = chip.get(r::Chip::REV) as u8;
        if !matches!(id, 0x4390 | 0x4394) || chip.get(r::Chip::TYPE) != 6 {
            return Err(Unsupported::Chip.into());
        }
        if Quirks::for_revision(revision).contains(Quirks::KICKSTART) {
            Self::kickstart(p)?;
        }
        self.mailbox_mask(0)?;
        let pending = read(&self.bar, r::MAILBOX_INT)?;
        self.bar.write(r::MAILBOX_INT, pending & 0xffff);
        self.domain(h).await?;
        let erom = read(&self.bar, r::EROM_PTR)?;
        let mut page = None;
        let cores = nci::scan(erom, |addr| {
            let want = addr & !0xfff;
            if page != Some(want) {
                select(p, c::BAR0_WIN, want)?;
                page = Some(want);
            }
            let word = self.bar.read(r::WINDOW.at((addr & 0xfff) as usize / 4, 4));
            if word == u32::MAX {
                self.presence()?;
            }
            Ok(word)
        })?;
        let quirks = Quirks::detected(revision, cores.pcie);
        self.cold_boot(quirks)?;
        let secure = !quirks.contains(Quirks::NO_SECURITY_STATUS)
            && read(&self.bar, r::DAR_SECURITY_STATUS)? & 2 != 0;
        select(
            p,
            c::SUBSYSTEM_CONTROL,
            config(p, c::SUBSYSTEM_CONTROL)? | 0x300,
        )?;
        if !self.core_up(p, &cores.arm, true)? {
            self.reset(h, p, &cores.arm, true).await?;
        }
        if !self.core_up(p, &cores.memory, false)? {
            self.reset(h, p, &cores.memory, false).await?;
        }
        let reported_bytes = self.banks(p, &cores.memory)?;
        if reported_bytes == 0 {
            return Err(Fault::Ram {
                bytes: reported_bytes,
            }
            .into());
        }
        select(p, c::BAR1_WIN, self.window())?;
        self.tcm.write32((POINTER - self.window()) as usize, 0);
        command(p, true)?;
        Ok(Detected {
            id,
            revision,
            quirks,
            cores,
            secure,
            reported_bytes,
        })
    }

    // Cold-start PMU regulator workaround for 4390 revisions 2 and 5.
    fn kickstart(p: &impl PciConfig) -> Result<()> {
        select(p, c::BAR0_WIN, 0x1801_8000)?;
        p.write32(c::SUBSYSTEM_CONTROL, 0x800c0);
        p.write32(c::INDBP_ADDR, 0x658);
        p.write32(c::INDBP_DATA, 11);
        p.write32(c::INDBP_ADDR, 0x65c);
        p.write32(c::INDBP_DATA, 0x1_2000);
        p.write32(c::BAR0_WIN, nci::ENUM_BASE);
        select(p, c::SUBSYSTEM_CONTROL, 0x80080)
    }

    // linux: dhd_pcie.c dhdpcie_bus_intr_init, PCIE_MB_D2H_MB_MASK.
    // Reading the same BAR drains the posted write before powering down
    // or allowing the parent to deliver interrupts.
    pub(crate) fn mailbox_mask(&self, wanted: u16) -> Result<()> {
        self.bar.write(r::MAILBOX_MASK, u32::from(wanted));
        let got = read(&self.bar, r::MAILBOX_MASK)? as u16;
        if got != wanted {
            return Err(Fault::Mask { wanted, got }.into());
        }
        Ok(())
    }
    fn banks(&self, p: &impl PciConfig, memory: &Core) -> Result<u32> {
        select(p, c::BAR0_WIN, memory.base)?;
        let (rom, ram) = nci::banks(memory.revision, read(&self.bar, r::WINDOW)?);
        let mut bytes = 0;
        for i in 0..u32::from(ram) {
            self.bar.write(r::WINDOW.at(4, 4), u32::from(rom) + i);
            bytes += nci::bank_bytes(read(&self.bar, r::WINDOW.at(16, 4))?);
        }
        Ok(bytes)
    }

    fn dmp(p: &impl PciConfig, core: &Core) -> Result<Reg<r::Dmp>> {
        let control = core.control.ok_or(Unsupported::Core)?;
        select(p, c::BAR0_WIN, control & !0xfff)?;
        Ok(Reg::new((control & 0xfff) as usize))
    }
    fn core_up(&self, p: &impl PciConfig, core: &Core, halt: bool) -> Result<bool> {
        let dmp = read(&self.bar, Self::dmp(p, core)?)?;
        if !dmp.is_set(r::Dmp::CLOCK_EN)
            || dmp.is_set(r::Dmp::FGC)
            || dmp.is_set(r::Dmp::CPU_HALT) != halt
        {
            return Ok(false);
        }
        for wrapper in core.reset_order() {
            select(p, c::BAR0_WIN2, wrapper)?;
            if read(&self.bar, r::IDM_RESET_CONTROL)?.is_set(r::Reset::ENTRY) {
                return Ok(false);
            }
        }
        Ok(true)
    }
    async fn control(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        reg: Reg<r::Dmp>,
        value: u32,
    ) -> Result<()> {
        self.bar.write(reg, r::Dmp(value));
        wait::field(
            h,
            Wait::Clock,
            &self.bar,
            reg,
            Field::new(0, 32),
            value,
            self.cfg.timeouts.reset,
        )
        .await?;
        Ok(())
    }
    // linux: nciutils.c nci_core_reset_enable and nci_core_reset_iface.
    async fn reset(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
        core: &Core,
        halt: bool,
    ) -> Result<()> {
        let reg = Self::dmp(p, core)?;
        let old = read(&self.bar, reg)?;
        self.control(h, reg, old.0 & !3).await?;
        let held = u32::from(halt) << 5;
        self.control(h, reg, held).await?;
        for asserted in [true, false] {
            for wrapper in core.reset_order() {
                select(p, c::BAR0_WIN2, wrapper)?;
                let reset = read(&self.bar, r::IDM_RESET_CONTROL)?;
                self.bar.write(
                    r::IDM_RESET_CONTROL,
                    reset.with(r::Reset::ENTRY, u32::from(asserted)),
                );
                wait::bit(
                    h,
                    Wait::Reset,
                    &self.bar,
                    r::IDM_RESET_CONTROL,
                    r::Reset::ENTRY,
                    asserted,
                    self.cfg.timeouts.reset,
                )
                .await?;
            }
            for gates in [1, 3, u32::from(!asserted)] {
                self.control(h, reg, held | gates).await?;
            }
        }
        Ok(())
    }
    pub(crate) async fn release_cpu(
        &self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
        core: &Core,
    ) -> Result<()> {
        let reg = Self::dmp(p, core)?;
        let old = read(&self.bar, reg)?;
        self.control(h, reg, old.without(r::Dmp::CPU_HALT).0).await
    }

    /// A PCI suspend snapshot is available, including after a partial
    /// configuration failure. Restore it before accessing the BARs.
    pub const fn pci_saved(&self) -> bool {
        self.retained.is_some()
    }
    fn snapshot_error(err: hw::pci::SaveError) -> Error {
        match err {
            hw::pci::SaveError::Gone => Error::Gone,
            e => Fault::Retained(e).into(),
        }
    }
    pub(crate) fn save_pci(&mut self, p: &impl PciConfig) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let saved = if let Some((saved, _)) = self.retained {
            saved
        } else {
            let saved = hw::pci::SavedFunction::capture(p).map_err(Self::snapshot_error)?;
            if saved.key().id != self.cfg.key.id {
                return Err(Unsupported::Chip.into());
            }
            self.retained = Some((saved, Windows::save(p)?));
            saved
        };
        saved.quiesce(p).map_err(Self::snapshot_error)
    }
    pub(crate) fn restore_pci(&mut self, p: &impl PciConfig) -> Result<()> {
        if self.state != State::Suspended {
            return Err(Invalid::State.into());
        }
        let (saved, windows) = self.retained.ok_or(Invalid::State)?;
        // linux: dhd_pcie_linux.c dhdpcie_resume_dev restores
        // PCI_BAR1_WIN. Check the endpoint before vendor writes and
        // keep mastering off until all selectors have been verified.
        saved.quiesce(p).map_err(Self::snapshot_error)?;
        windows.restore(p)?;
        saved.restore(p).map_err(Self::snapshot_error)?;
        self.retained = None;
        Ok(())
    }
    /// Mask interrupts, disable PCI bus mastering, halt the CPU and
    /// restore the original windows. May be retried after a failure.
    /// Quiesce the PCI function before recycling DMA memory.
    pub async fn stop(
        &mut self,
        h: &(impl Sleep + Diag + ?Sized),
        p: &impl PciConfig,
    ) -> Result<()> {
        if self.pci_saved() {
            return Err(Invalid::State.into());
        }
        enter(h, &mut self.state, State::Stopping);
        if let Some(saved) = self.saved {
            command(p, false)?;
            self.mailbox_mask(0)?;
            if let Some(chip) = self.detected {
                self.domain(h).await?;
                self.reset(h, p, &chip.cores.arm, true).await?;
            }
            self.restore_domains()?;
            saved.restore(p)?;
        }
        self.release_removed(h);
        Ok(())
    }
    /// Forget hardware state without access. Use only after external
    /// reset or removal and after containing DMA.
    pub fn release_removed(&mut self, h: &(impl Diag + ?Sized)) {
        self.saved = None;
        self.retained = None;
        self.detected = None;
        self.pointer = 0;
        self.verification = None;
        self.domains = power::Domains::default();
        enter(h, &mut self.state, State::Stopped);
    }
}

//! Signals of the secure processor subsystem, in registers instead of
//! SMP2P. linux: spss_generic_handler, check_status in qcom_spss.c
use crate::{
    Error, Fault, Invalid, Result, Sideband, Signals,
    error::{SCRATCH, WINDOW, transport},
};
use hw::{Barrier, DmaBuffer, Fence, Hal, Kind, Mmio, Reg};
use mdt::PAGE;
use scm::{
    Scm,
    memory::{self, Grant, HLOS, RW, Region},
};

hw::regs! {
    /// The SP2SOC page, at 0x188_1000 on the SM8850.
    pub map SP2SOC {
        /// Size of the loaded image in words.
        CODE_SIZE: u32 = 0x008, unordered;
        /// Pending signals.
        STATUS: u32 = 0x01c, unordered;
        /// Write ones to clear.
        CLEAR: u32 = 0x024, unordered;
        /// Ones hold a signal back.
        MASK: u32 = 0x028, unordered;
        /// Boot ROM status.
        ROM: u32 = 0x03c, unordered;
        /// Bit 0 is clear while the processor runs.
        GENERAL: u32 = 0x100, unordered;
        /// First and second error word, for the log.
        SPARE: u32 = 0x100c, array(2, 4), unordered;
        /// Why the ready signal was raised, zero for readiness.
        CAUSE: u32 = 0x1014, unordered;
    }
}
/// Software is ready, or stopped for the reason in [`CAUSE`].
/// `qcom,spss-scsr-bits` of the SM8850.
pub const READY: u32 = 1 << 24;
/// The boot ROM is done.
pub const ROM_DONE: u32 = 1 << 25;
/// The watchdog bit.
pub const WATCHDOG: u32 = 0x4455_4d50;

const fn rom_failed(v: u32) -> bool {
    v >> 24 == 0xef
}

/// The register page as a [`Sideband`]. Use it with
/// [`Subsystem::SPSS`](crate::Subsystem::SPSS), whose main controller never
/// asks for a stop.
#[derive(Debug)]
pub struct Spss<M> {
    m: M,
    armed: bool,
}

/// Error words for the log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    /// Boot ROM status. The top byte is `0xef` after a failure.
    pub rom: u32,
    /// The three spare words, the last one with the cause.
    pub spare: [u32; 3],
}

impl<M: Mmio> Spss<M> {
    /// Bind the page. No I/O.
    pub const fn new(m: M) -> Self {
        Self { m, armed: false }
    }
    fn read(&self, r: Reg<u32>) -> core::result::Result<u32, Kind> {
        match self.m.read(r) {
            u32::MAX => Err(Kind::Gone),
            v => Ok(v),
        }
    }
    /// The bootloader started the processor, so attach instead of booting.
    /// linux: qcom_spss_probe
    pub fn running(&self) -> Result<bool> {
        let v = self
            .read(GENERAL)
            .map_err(|k| transport(k, Fault::Signals))?;
        Ok(v & 1 == 0)
    }
    /// Bytes of the carveout the image takes, as its header says.
    /// linux: get_spss_image_size
    pub fn image_size(&self) -> Result<u64> {
        let words = self
            .read(CODE_SIZE)
            .map_err(|k| transport(k, Fault::Signals))?;
        let size = u64::from(words) * 4;
        if size == 0 || !size.is_multiple_of(PAGE) {
            return Err(WINDOW);
        }
        Ok(size)
    }
    /// What went wrong. Every value is possible, so a lost device is not
    /// told apart.
    /// linux: clear_pbl_done, clear_sw_init_done_error
    pub fn report(&self) -> Report {
        Report {
            rom: self.m.read(ROM),
            spare: [
                self.m.read(SPARE),
                self.m.read(SPARE.at(1, 4)),
                self.m.read(CAUSE),
            ],
        }
    }
    /// Hold all signals back, after a shutdown. The next boot lets them
    /// through once the image was started.
    /// linux: mask_scsr_irqs
    pub fn mask(&mut self) {
        self.m.write(MASK, u32::MAX);
        self.armed = false;
    }
    fn sample(&mut self) -> core::result::Result<Signals, Kind> {
        let first = !self.armed;
        if first {
            self.m.write(MASK, !(READY | ROM_DONE));
            self.armed = true;
        }
        let status = self.read(STATUS)?;
        let mut out = Signals::NONE;
        if status & READY != 0 {
            let cause = self.read(CAUSE)?;
            self.m.write(CLEAR, READY);
            out |= match cause {
                0 => Signals::READY,
                WATCHDOG => Signals::WATCHDOG,
                // Linux logs this and lets the start time out.
                _ => Signals::FATAL,
            };
        }
        if status & ROM_DONE != 0 {
            self.m.write(CLEAR, ROM_DONE);
        }
        // A failed boot ROM never gets to the ready signal.
        if (first || status & ROM_DONE != 0) && rom_failed(self.read(ROM)?) {
            out |= Signals::FATAL;
        }
        Ok(out)
    }
}

impl<M: Mmio> Sideband for Spss<M> {
    type Error = Kind;
    fn take<H: Hal + ?Sized>(
        &mut self,
        _: &H,
    ) -> impl Future<Output = core::result::Result<Signals, Kind>> {
        core::future::ready(self.sample())
    }
    fn force_stop<H: Barrier + ?Sized>(
        &mut self,
        _: &H,
        _: bool,
    ) -> core::result::Result<(), Kind> {
        Err(Kind::Unsupported)
    }
}

/// The secure processor.
const SPSS_SP: u8 = 0x1a;

/// Share the part of the carveout behind the image with the processor,
/// which keeps its own data there. Once, before the first boot: it stays
/// shared over a restart. The transfer erases memory, so the last page,
/// written by an earlier boot stage, passes through `keep`. `scratch`
/// is an assignment list like [`Buffers::assignment`](crate::Buffers).
/// linux: manage_unused_pil_region_memory
pub async fn share_rest<S: Scm + ?Sized, H: Hal + ?Sized>(
    secure: &mut S,
    h: &H,
    carveout: &mut impl DmaBuffer,
    image: u64,
    scratch: &mut impl DmaBuffer,
    keep: &mut [u8; PAGE as usize],
) -> Result<()> {
    let len = carveout.len();
    if image == 0
        || !image.is_multiple_of(PAGE)
        || !(len as u64).is_multiple_of(PAGE)
        || image >= len as u64
    {
        return Err(WINDOW);
    }
    let last = len - keep.len();
    carveout.sync_for_cpu(last, keep.len());
    h.fence(Fence::DmaRead);
    carveout.read_bytes(last, keep);
    let grants = [HLOS, SPSS_SP].map(|vmid| Grant {
        vmid,
        permissions: RW,
    });
    let rest = Region {
        base: carveout.bus_addr().0 + image,
        size: len as u64 - image,
    };
    let mut owners = 1 << HLOS;
    let r = memory::assign(secure, h, scratch, &[rest], &mut owners, &grants).await;
    r.map_err(|e| match e {
        scm::Error::Device(scm::Fault::Service(code)) => Error::Device(Fault::Service(code)),
        scm::Error::Invalid(scm::Invalid::Scratch) => SCRATCH,
        scm::Error::Invalid(_) => Error::Invalid(Invalid::Window),
        e => transport(e, Fault::Transport),
    })?;
    carveout.write_bytes(last, keep);
    carveout.sync_for_device(last, keep.len());
    h.fence(Fence::DmaWrite);
    Ok(())
}

//! Register-driven Samsung JPEG codec. The model reads and writes DMA
//! planes, interprets both table banks and drives an actual baseline
//! Huffman codec with integer DCT and color conversion.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod codec;
mod pixels;
mod transform;

use core::time::Duration;
use exynos_smfc::{Variant, regs as r};
use hw::{DmaBuffer, Instant, Reg, time::us};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated register aperture.
pub const SIZE: usize = 0x400;

/// Model resources, identity and timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Modeled capability row.
    pub variant: Variant,
    /// Opaque version returned by the identification register.
    pub version: u32,
    /// Launch to processing delay.
    pub latency: Duration,
    /// Maximum raw pixels per simulated image.
    pub max_pixels: usize,
    /// Maximum compressed allocation or burst read, in bytes.
    pub max_stream: usize,
    /// Require an explicit [`SmfcModel::camera_ready`] before HWFC completion.
    pub camera_handshake: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            variant: Variant::Exynos8890,
            version: 0x100,
            latency: us(300),
            max_pixels: 4_194_304,
            max_stream: 32 * 1024 * 1024,
            camera_handshake: false,
        }
    }
}

/// Deterministic model fault injection.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Ignore reset release until recovery.
    ResetStuck,
    /// Leave the next request in flight until reset.
    Stall,
    /// Override primary and secondary completion status.
    Status(u32, u32),
    /// Override the encoder's primary payload length.
    Size(u32),
    /// Clear injected faults. A stalled job still requires a reset.
    Recover,
}

#[derive(Clone, Copy)]
struct Mapping {
    start: u64,
    len: u64,
}

impl Mapping {
    fn new(buffer: &impl DmaBuffer) -> Self {
        Self {
            start: buffer.bus_addr().0,
            len: buffer.len() as u64,
        }
    }
    fn available(self, addr: u64) -> Option<u64> {
        let offset = addr.checked_sub(self.start)?;
        Some(
            self.len
                .checked_sub(offset)?
                .min((1u64 << 32).checked_sub(addr)?),
        )
    }
}

/// One codec instance and its two DMA mappings.
pub struct SmfcModel {
    cfg: ModelConfig,
    regs: [u32; SIZE / 4],
    presence: Presence,
    mapped: Option<[Mapping; 2]>,
    pending: Option<Instant>,
    awaiting_camera: bool,
    stalled: bool,
    stuck: bool,
    status: Option<(u32, u32)>,
    size: Option<u32>,
    launches: u64,
    resets: u64,
}

impl SmfcModel {
    /// Construct a powered, reset codec.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            regs: [0; SIZE / 4],
            presence: Presence::new(SIZE),
            mapped: None,
            pending: None,
            awaiting_camera: false,
            stalled: false,
            stuck: false,
            status: None,
            size: None,
            launches: 0,
            resets: 0,
        };
        m.restore();
        m
    }

    /// Model settings.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Restrict DMA to two allocations from this same simulation.
    pub fn map(&mut self, input: &impl DmaBuffer, output: &impl DmaBuffer) {
        self.mapped = Some([Mapping::new(input), Mapping::new(output)]);
    }
    /// Revoke both DMA windows.
    pub fn unmap_all(&mut self) {
        self.mapped = None;
    }
    /// Disconnect this device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Observe a stored register.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    /// Number of launch writes accepted.
    pub const fn launches(&self) -> u64 {
        self.launches
    }
    /// Number of reset assertions observed.
    pub const fn resets(&self) -> u64 {
        self.resets
    }
    /// Whether a camera transfer awaits the external source.
    pub const fn awaiting_camera(&self) -> bool {
        self.awaiting_camera
    }

    /// Signal that the upstream camera has populated this frame.
    /// Returns false if no camera transfer is waiting.
    pub fn camera_ready(&mut self, cx: &mut Ctx) -> bool {
        if !self.awaiting_camera || !self.presence.is_present() {
            return false;
        }
        self.awaiting_camera = false;
        self.schedule(cx);
        true
    }

    /// Inject a persistent reset fault or one-shot transfer fault.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::ResetStuck => self.stuck = true,
            Fault::Stall => self.stalled = true,
            Fault::Status(a, b) => self.status = Some((a, b)),
            Fault::Size(n) => self.size = Some(n),
            Fault::Recover => {
                self.stalled = false;
                self.stuck = false;
                self.status = None;
                self.size = None;
            }
        }
    }

    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    fn restore(&mut self) {
        self.pending = None;
        self.awaiting_camera = false;
        self.regs.fill(0);
        self.set(r::IP_VERSION_NUMBER, self.cfg.version);
        self.set(r::INT_EN, 1 << 5);
    }

    fn schedule(&mut self, cx: &Ctx) {
        self.pending = Some(cx.now() + self.cfg.latency);
    }

    fn launch(&mut self, cx: &Ctx, control: u32) {
        self.launches = self.launches.saturating_add(1);
        if core::mem::take(&mut self.stalled) {
            return;
        }
        if control & r::HWFC != 0 && self.cfg.camera_handshake {
            self.awaiting_camera = true;
        } else {
            self.schedule(cx);
        }
    }

    fn finish(&mut self, cx: &mut Ctx) {
        let ctrl = self.word(r::MAIN_CNTL);
        let second = ctrl & r::BTB != 0;
        let mode = ctrl & r::CODECON_MASK;
        let camera = ctrl & r::HWFC != 0;
        let irq = self.word(r::INT_EN);
        let valid = ctrl & r::HUFFMAN != 0
            && irq & r::MAX_COMPRESSED_SIZE != 0
            && (!camera || (self.cfg.variant.camera() && irq & (r::TIMER | (1 << 5)) == r::TIMER))
            && (!second || self.cfg.variant.dual())
            && self.word(r::SEC_CNTL) == u32::from(second);
        let mut a = 1;
        let mut b = 0;
        if valid && mode == r::COMPRESS {
            if let Some(size) = self.encode(cx, false) {
                let actual = self.size.take().unwrap_or(size);
                self.set(r::MAIN_STREAM_SIZE, actual);
                a = r::DONE;
                if second {
                    if let Some(n) = self.encode(cx, true) {
                        self.set(r::SEC_STREAM_SIZE, n);
                        b = r::DONE;
                    } else {
                        b = 1;
                    }
                }
            }
        } else if valid
            && mode == r::DECOMPRESS
            && !camera
            && !second
            && self.cfg.variant.decode()
            && self.decode(cx).is_some()
        {
            a = r::DONE;
        }
        let (main, secondary) = self.status.take().unwrap_or((a, b));
        self.set(r::MAIN_INT_STATUS, main);
        self.set(r::SEC_INT_STATUS, secondary);
    }
}

impl DwordRegs for SmfcModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off != r::MAIN_CNTL.offset {
            if off != r::IP_VERSION_NUMBER.offset {
                self.regs[off / 4] = v;
            }
            return;
        }
        if v & r::RELEASE == 0 {
            self.resets = self.resets.saturating_add(1);
            self.restore();
            return;
        }
        if self.stuck {
            return;
        }
        let old = self.word(r::MAIN_CNTL);
        self.set(r::MAIN_CNTL, v);
        if v & r::CODECON_MASK != 0 && old & r::CODECON_MASK == 0 {
            self.launch(cx, v);
        } else if v & r::CODECON_MASK == 0 {
            self.pending = None;
            self.awaiting_camera = false;
            self.set(r::MAIN_INT_STATUS, 0);
            self.set(r::SEC_INT_STATUS, 0);
        }
    }
}

impl Device for SmfcModel {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let at = self.pending?;
        if cx.now() < at {
            return Some(at);
        }
        self.pending = None;
        self.finish(cx);
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && self.word(r::MAIN_CNTL) & r::INTERRUPT != 0
            && (self.word(r::MAIN_INT_STATUS) | self.word(r::SEC_INT_STATUS)) != 0
    }
}

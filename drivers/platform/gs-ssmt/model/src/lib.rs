//! Tensor SSMT register model with optional client signal resolution.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use gs_ssmt::{Aperture, Field, Mode};
use hw::Reg;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Register view and straps.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Mapped subset.
    pub aperture: Aperture,
    /// Operating mode returned by the full window.
    pub mode: Mode,
    /// Implemented stream indices.
    pub streams: u128,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            aperture: Aperture::Full,
            mode: Mode::Clamp,
            streams: u128::MAX,
        }
    }
}

/// Fault controls. Snapshot values can also be seeded via [`Model::seed`].
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Ignore all writes to the supplied register offset.
    Stuck(Reg<u32>),
    /// Change the reported index mode.
    Mode(u32),
    /// Clear fault injection, returning to the configured mode.
    Clear,
}

/// Values presented at a transaction boundary.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Signals {
    /// Client or mapped virtual ID.
    pub vid: u32,
    /// Physical partition ID.
    pub pid: u32,
    /// AXI cacheability.
    pub cache: u32,
    /// Read or write allocation.
    pub allocate: u32,
}

/// The seven non-secure dword arrays. Register decoding follows
/// gxp-gsx01-ssmt.h independently of the driver's offset selection.
pub struct Model {
    config: ModelConfig,
    presence: Presence,
    mode: u32,
    words: [[u32; 128]; 7],
    stuck: Option<usize>,
    rejected: Option<usize>,
}

impl Model {
    /// Start with cleared override words.
    pub fn new(config: ModelConfig) -> Self {
        let extent = match config.aperture {
            Aperture::Full => 0x4a00,
            Aperture::Identity(_) => 0x400,
            Aperture::Cache => 0xa00,
        };
        Self {
            config,
            presence: Presence::new(extent),
            mode: config.mode as u32,
            words: [[0; 128]; 7],
            stuck: None,
            rejected: None,
        }
    }
    /// Original configuration.
    pub const fn config(&self) -> &ModelConfig {
        &self.config
    }
    /// Remove all register access.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Alter write acceptance or the exposed mode.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Stuck(reg) => self.stuck = Some(reg.offset),
            Fault::Mode(mode) => self.mode = mode,
            Fault::Clear => {
                self.stuck = None;
                self.mode = self.config.mode as u32;
            }
        }
    }
    /// Preload an inherited value. Returns false outside the implemented subset.
    pub fn seed(&mut self, field: Field, index: u8, word: u32) -> bool {
        if !self.present(field as usize, index as usize) {
            return false;
        }
        self.words[field as usize][usize::from(index)] = word;
        true
    }
    /// Current override value.
    pub fn word(&self, field: Field, index: u8) -> Option<u32> {
        (self.present(field as usize, usize::from(index)))
            .then(|| self.words[field as usize][usize::from(index)])
    }
    /// First nonexistent or read-only register written, or missing register read.
    pub const fn rejected(&self) -> Option<usize> {
        self.rejected
    }
    /// Apply overrides at an already selected stream or context index.
    pub fn resolve(&self, index: u8, write: bool, incoming: Signals) -> Option<Signals> {
        if index >= 128 || self.config.streams & (1 << index) == 0 {
            return None;
        }
        let select = |read, write_field, value| match self
            .word(if write { write_field } else { read }, index)
        {
            Some(n) if n & 0x8000_0000 == 0 => n,
            _ => value,
        };
        Some(Signals {
            vid: select(Field::ReadVid, Field::WriteVid, incoming.vid),
            pid: select(Field::ReadPid, Field::WritePid, incoming.pid),
            cache: select(Field::AxCache, Field::AxCache, incoming.cache),
            allocate: select(Field::ReadAllocate, Field::WriteAllocate, incoming.allocate),
        })
    }
    fn present(&self, bank: usize, index: usize) -> bool {
        if index >= 128 || self.config.streams & (1 << index) == 0 {
            return false;
        }
        match self.config.aperture {
            Aperture::Full => bank < 7,
            Aperture::Identity(_) => bank < 2,
            Aperture::Cache => (2..7).contains(&bank),
        }
    }
    fn locate(&self, off: usize) -> Option<(usize, usize)> {
        let absolute = match self.config.aperture {
            Aperture::Full => off,
            Aperture::Identity(_) => off + 0x1000,
            Aperture::Cache => off + 0x4000,
        };
        let bank = match absolute {
            0x1000..=0x13ff => (absolute - 0x1000) / 512,
            0x4000..=0x49ff => 2 + (absolute - 0x4000) / 512,
            _ => return None,
        };
        let i = absolute % 512 / 4;
        self.present(bank, i).then_some((bank, i))
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if self.config.aperture == Aperture::Full && off == 4 {
            return self.mode;
        }
        if let Some((b, i)) = self.locate(off) {
            self.words[b][i]
        } else {
            self.rejected.get_or_insert(off);
            u32::MAX
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, off: usize, v: u32) {
        if self.stuck == Some(off) {
            return;
        }
        if let Some((b, i)) = self.locate(off) {
            self.words[b][i] = v;
        } else {
            self.rejected.get_or_insert(off);
        }
    }
}

impl Device for Model {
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
}

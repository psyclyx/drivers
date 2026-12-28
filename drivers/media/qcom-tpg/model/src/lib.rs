//! Independent TPG and shared TOP mux simulation. Decode the three
//! banks and build packed RAW images for downstream decoder tests.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod v14;
use csi2::{Bayer, DataType, PacketId, Phy, Raw};
use hw::Reg;
use qcom_tpg::regs as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated TOP window starts just after the generator registers.
/// Real hardware uses a separate mapping.
pub const TOP_BASE: usize = 0x100;
/// Combined simulated window length.
pub const SIZE: usize = TOP_BASE + 0x20;

/// Device parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Revision register.
    pub version: u32,
    /// Initial TOP selection.
    pub mux: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: r::V101,
            mux: 0,
        }
    }
}

/// Persistent device fault.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Drop mux writes.
    Mux,
    /// Ignore the control register.
    Control,
    /// Keep the enable but discard lane configuration.
    Lanes,
    /// Normal operation.
    #[default]
    Recover,
}

/// TPG and the shared source mux.
pub struct TpgModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: [u32; SIZE / 4],
    fault: Fault,
}
impl TpgModel {
    /// Powered up, generator disabled.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; SIZE / 4];
        regs[r::HW_VERSION.offset / 4] = cfg.version;
        regs[(TOP_BASE + r::MUX.offset) / 4] = cfg.mux;
        Self {
            cfg,
            presence: Presence::new(SIZE),
            regs,
            fault: Fault::Recover,
        }
    }
    /// Initial hardware parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Remove the simulated device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Select or clear a persistent fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = f;
    }
    /// Read a generator register without side effects.
    #[must_use]
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    /// Current shared mux selection.
    #[must_use]
    pub fn mux(&self) -> u32 {
        self.regs[(TOP_BASE + r::MUX.offset) / 4]
    }
    /// Decode one active emitter. A clear mux bit suppresses output.
    #[must_use]
    pub fn source(&self, index: u8, slot: usize) -> Option<Source> {
        let ctrl = self.word(r::CTRL);
        if !self.presence.is_present()
            || self.mux() & 1u32.checked_shl(u32::from(index))? == 0
            || ctrl & 7 != 7
        {
            return None;
        }
        let vc = self.word(r::VC_CFG0);
        let count = [1, 3, 4, 2][((vc >> 8) & 3) as usize];
        if slot >= count {
            return None;
        }
        let code = self.word(r::PAYLOAD.at(slot, 4));
        let dt = DataType::new(self.word(r::DT.at(slot, 4)) as u8)?;
        let raw = dt.raw()?;
        if raw.bits() != *[6, 8, 10, 12, 14, 16].get((code >> 16) as usize)? {
            return None;
        }
        let packet = PacketId::new((vc & 15) as u8, dt)?;
        let shape = self.word(r::GEOMETRY.at(slot, 4));
        let width = (shape >> 16) as u16;
        let height = (shape & 0x3fff) as u16;
        if height == 0 {
            return None;
        }
        let bytes = raw.word_count(u32::from(width))?;
        let phase = match self.word(r::COMMON_GEN_CFG) {
            0 => Bayer::Rggb,
            1 => Bayer::Grbg,
            2 => Bayer::Bggr,
            3 => Bayer::Gbrg,
            _ => return None,
        };
        Some(Source {
            packet,
            width,
            height,
            phase,
            word_count: bytes,
            phy: if ctrl & 8 != 0 { Phy::Cphy } else { Phy::Dphy },
            lanes: ((ctrl >> 4) & 3) as u8 + 1,
            raw,
            code,
            bars: self.word(r::COLOR_BAR_CFG),
            seed: self.word(r::LFSR_SEED),
        })
    }
}

impl DwordRegs for TpgModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, _: &mut Ctx, off: usize, v: u32) {
        if off == r::HW_VERSION.offset || off == r::HW_STATUS.offset {
            return;
        }
        if off == TOP_BASE + r::MUX.offset && self.fault == Fault::Mux {
            return;
        }
        if off == r::CTRL.offset {
            match self.fault {
                Fault::Control => return,
                Fault::Lanes => {
                    self.regs[off / 4] = v & 7;
                    return;
                }
                _ => (),
            }
        }
        self.regs[off / 4] = v;
    }
}
impl Device for TpgModel {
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

/// Decoded active slot and packet metadata.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Source {
    /// Packet identifier.
    pub packet: PacketId,
    /// Active samples per row.
    pub width: u16,
    /// Active lines.
    pub height: u16,
    /// Byte length of each packet payload.
    pub word_count: u16,
    /// Pixel phase.
    pub phase: Bayer,
    /// Interface mode.
    pub phy: Phy,
    /// Active lane or trio count.
    pub lanes: u8,
    raw: Raw,
    code: u32,
    bars: u32,
    seed: u32,
}

impl Source {
    /// Bytes of packed active data, excluding headers, checksums and blanking.
    #[must_use]
    pub fn bytes(&self) -> usize {
        usize::from(self.word_count) * usize::from(self.height)
    }
    fn bars(&self, x: u32, y: u32) -> u16 {
        let bin = (x * 8 / u32::from(self.width)) as u8;
        let rgb = if self.bars & 1 != 0 {
            (self.bars >> 2) as u8 & 7
        } else if self.bars & 32 != 0 && 2 * y >= u32::from(self.height) {
            bin
        } else {
            7 - bin
        };
        let component = match self.phase.crop(x, y) {
            Bayer::Rggb => 4,
            Bayer::Grbg | Bayer::Gbrg => 2,
            Bayer::Bggr => 1,
        };
        if rgb & component != 0 { u16::MAX } else { 0 }
    }
    fn sample(&self, x: u32, y: u32, state: &mut u32) -> u16 {
        let pos = y * u32::from(self.width) + x;
        let value = match self.code & 15 {
            0 => pos as u16,
            1 => {
                if pos & 1 == 0 {
                    0x5555
                } else {
                    0xaaaa
                }
            }
            2 => 0,
            3 => u16::MAX,
            4 => {
                let tap = (*state ^ (*state >> 1) ^ (*state >> 21) ^ (*state >> 31)) & 1;
                *state = (*state >> 1) | (tap << 31);
                *state as u16
            }
            5 => u16::from_le_bytes([(self.code >> 4) as u8; 2]),
            6 => (x ^ y) as u16,
            7 => {
                if 4 * x / u32::from(self.width) == 1 && 4 * y / u32::from(self.height) == 1 {
                    u16::MAX
                } else {
                    0
                }
            }
            _ => self.bars(x, y),
        };
        value & (u16::MAX >> (16 - self.raw.bits()))
    }
    /// Fill exactly one frame. Random, complex and color modes use deterministic
    /// model samples. The method does not simulate line or frame timing.
    #[must_use]
    pub fn generate(&self, out: &mut [u8]) -> bool {
        if out.len() != self.bytes()
            || self.width == 0
            || self.height == 0
            || self.raw.word_count(u32::from(self.width)) != Some(self.word_count)
        {
            return false;
        }
        let mut samples = vec![0u16; usize::from(self.width)];
        let mut state = self.seed;
        for (y, row) in out
            .chunks_exact_mut(usize::from(self.word_count))
            .enumerate()
        {
            for (x, value) in samples.iter_mut().enumerate() {
                *value = self.sample(x as u32, y as u32, &mut state);
            }
            if self.raw.pack_wire(&samples, row).is_err() {
                return false;
            }
        }
        true
    }
}

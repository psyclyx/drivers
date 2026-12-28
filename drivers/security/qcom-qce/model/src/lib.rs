//! QCE5 with a real BAM model. Input and command snapshots are
//! available for synthetic test vectors only. The engine accepts
//! scripted cipher and hash results and performs no cryptography.
#![forbid(unsafe_code)]
pub mod fixture;
use core::time::Duration;
use dma::bam::Flags;
use hw::{Instant, Reg, time::us};
use qcom_bam::Layout;
use qcom_bam_model::{BamModel, Produced, Target};
use qcom_qce::{regs as r, wire::RESULT_BYTES};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};
/// BAM register aperture in the combined model.
pub const BAM: usize = 0x20000;
/// Physical address used for synthetic DMA command elements.
pub const BASE: u32 = 0x0020_0000;
/// Combined register map.
pub fn map() -> hw::RegMap {
    static MAP: std::sync::LazyLock<Vec<hw::RegInfo>> = std::sync::LazyLock::new(|| {
        let mut v = r::QCE.to_vec();
        v.extend(Layout::V1_7.map().iter().map(|reg| hw::RegInfo {
            offset: reg.offset + BAM,
            ..*reg
        }));
        v
    });
    &MAP
}
/// Engine and pipe properties.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Raw QCE revision.
    pub version: u32,
    /// Available cipher and authentication units.
    pub engines: u32,
    /// Physical register base for BAM commands.
    pub base: u32,
    /// Simulated response latency.
    pub latency: Duration,
    /// BAM v1.7 privileges.
    pub bam: qcom_bam_model::ModelConfig,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x0503_0001,
            engines: 0x1df,
            base: BASE,
            latency: us(2),
            bam: qcom_bam_model::ModelConfig::new(Layout::V1_7, 0),
        }
    }
}
/// Synthetic output of a single user request.
#[derive(Clone, Default)]
pub struct Response {
    /// Complete cipher output, including CCM tag on encryption. Omit
    /// formatted CCM associated data and burst padding.
    pub data: Vec<u8>,
    /// Digest in byte order.
    pub digest: [u8; 32],
    /// Hash continuation words.
    pub count: [u32; 2],
    /// Counter or chaining state on completion.
    pub iv: [u8; 16],
    /// Additional status bits including MAC_FAILED.
    pub status: u32,
    /// Secondary status.
    pub detail: u32,
}
/// A completed input including synthetic register values and payload.
#[derive(Default)]
pub struct Frame {
    values: BTreeMap<usize, u32>,
    /// Input stream from all data descriptors.
    pub input: Vec<u8>,
    /// Physical consumer pipe.
    pub pipe: u8,
    /// Dedicated key aperture used to start the operation.
    pub hardware: bool,
}
impl Frame {
    /// Inspect the programmed word before context clear.
    pub fn get(&self, reg: Reg<u32>) -> Option<u32> {
        self.values.get(&reg.offset).copied()
    }
    fn word(&self, reg: Reg<u32>) -> u32 {
        self.get(reg).unwrap_or(0)
    }
}
/// Errors, stalls and malformed DMA completions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    /// Stall producer pipe until released.
    Hold,
    /// Make one DMA completion shorter than requested.
    Short,
    /// Alter the completion status.
    Status(u32),
    /// Simulate a busy engine on the exclusive aperture.
    Busy,
    /// Underlying provider fault.
    Bam(qcom_bam_model::Fault),
}
struct Output {
    data: VecDeque<u8>,
    when: Instant,
    pipe: u8,
}
/// QCE peripheral with independent command interpretation.
pub struct Core {
    cfg: ModelConfig,
    registers: BTreeMap<usize, u32>,
    frames: Vec<Frame>,
    active: Option<Frame>,
    scripts: VecDeque<Response>,
    out: VecDeque<Output>,
    status: u32,
    deferred: u32,
    inj: Option<Injection>,
    violations: usize,
}
impl Core {
    fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            registers: BTreeMap::new(),
            frames: vec![],
            active: None,
            scripts: VecDeque::new(),
            out: VecDeque::new(),
            status: 0,
            deferred: 0,
            inj: None,
            violations: 0,
        }
    }
    /// Position of the aperture in the addresses of command elements.
    fn window(&self) -> u32 {
        self.cfg.base
            & if self.cfg.version >> 24 > 5 {
                0x0003_ffff
            } else {
                0x00ff_ffff
            }
    }
    fn value(&self, o: usize) -> u32 {
        if o == r::CRYPTO_VERSION_REG.offset {
            self.cfg.version
        } else if o == r::CRYPTO_ENGINES_AVAIL.offset {
            self.cfg.engines
        } else if o == r::CRYPTO_STATUS_REG.offset {
            self.status
                | if self.inj == Some(Injection::Busy) || self.active.is_some() {
                    0x300
                } else {
                    0
                }
        } else {
            self.registers.get(&o).copied().unwrap_or(0)
        }
    }
    fn set(&mut self, o: usize, value: u32) -> bool {
        if hw::regmap::lookup(r::QCE, o).is_none() || !o.is_multiple_of(4) {
            return false;
        }
        if o == r::CRYPTO_PWR_CTRL.offset && self.cfg.version >> 16 < 0x0509
            || o == r::CRYPTO_KM_KEY_INDEX.offset && self.cfg.version >> 24 < 6
        {
            return false;
        }
        if o == r::CRYPTO_STATUS_REG.offset {
            self.status = value;
        }
        if o == r::CRYPTO_GOPROC_REG.offset || o == r::CRYPTO_GOPROC_QC_KEY_REG.offset {
            if self.active.is_some() || value != 7 {
                return false;
            }
            let context = self.registers.clone();
            let cfg = context.get(&0x1a400).copied().unwrap_or(0);
            if cfg & !0x1e0 != 0x000e_020e {
                return false;
            }
            self.active = Some(Frame {
                values: context,
                hardware: o == r::CRYPTO_GOPROC_QC_KEY_REG.offset,
                ..Default::default()
            });
            // The configuration persists across the status workaround.
            self.registers
                .retain(|&k, _| k == r::CRYPTO_CONFIG_REG.offset || k == r::CRYPTO_PWR_CTRL.offset);
        } else {
            self.registers.insert(o, value);
        }
        true
    }
    fn enqueue(&mut self, cx: &mut Ctx, frame: Frame) {
        let size = frame.word(r::CRYPTO_SEG_SIZE_REG) as usize;
        let encr = frame.word(r::CRYPTO_ENCR_SEG_CFG_REG);
        let auth = frame.word(r::CRYPTO_AUTH_SEG_CFG_REG);
        let length = frame.word(r::CRYPTO_ENCR_SEG_SIZE_REG) as usize;
        let start = frame.word(r::CRYPTO_ENCR_SEG_START_REG) as usize;
        let count = frame.word(r::CRYPTO_AUTH_SEG_SIZE_REG) as usize;
        let pipe = ((frame.word(r::CRYPTO_CONFIG_REG) >> 5) & 15) as u8 * 2;
        let copy = encr == 2 && length == 0 && size == 64 && auth == 0;
        let mut missing = false;
        let mut reply = if copy {
            Response {
                data: vec![0; 64],
                status: core::mem::take(&mut self.deferred),
                ..Default::default()
            }
        } else {
            self.scripts.pop_front().unwrap_or_else(|| {
                missing = true;
                Response::default()
            })
        };
        let mut valid = !missing
            && frame.pipe == pipe
            && size == frame.input.len()
            && size != 0
            && start + length <= size
            && count <= size;
        if let Some(Injection::Status(status)) = self.inj {
            self.inj = None;
            reply.status |= status;
        }
        let mut data = VecDeque::new();
        if (encr >> 6) & 15 == 4 {
            let tag = ((auth >> 9) & 31) as usize + 1;
            let decrypt = encr & (1 << 10) == 0;
            let expected = if decrypt {
                length.checked_sub(tag)
            } else {
                length.checked_add(tag)
            };
            valid &= expected == Some(reply.data.len())
                && start + length == size
                && auth & 7 == 2
                && tag <= 16
                && count == size.saturating_sub(if decrypt { tag } else { 0 })
                && start.is_multiple_of(16);
            data.extend(frame.input.iter().take(start).copied());
            data.extend(reply.data);
            let padding = if decrypt { tag } else { 64 - tag };
            data.resize(data.len() + padding, 0);
            if decrypt && self.cfg.version == 0x0503_0000 {
                self.deferred = reply.status & r::CRYPTO_MAC_FAILED;
                reply.status &= !r::CRYPTO_MAC_FAILED;
            }
        } else {
            valid &= reply.data.len() == if encr.trailing_zeros() >= 3 { 0 } else { size };
            data.extend(reply.data);
        }
        if !valid {
            self.violations += 1;
            reply.status |= 1;
        }
        let mut dump = [0; RESULT_BYTES];
        dump[..32].copy_from_slice(&reply.digest);
        dump[64..68].copy_from_slice(&reply.count[0].to_be_bytes());
        dump[68..72].copy_from_slice(&reply.count[1].to_be_bytes());
        dump[80..96].copy_from_slice(&reply.iv);
        self.status = reply.status | 2 | self.deferred;
        dump[96..100].copy_from_slice(&(reply.status | 2).to_be_bytes());
        dump[100..104].copy_from_slice(&reply.detail.to_be_bytes());
        data.extend(dump);
        let when = cx.now() + self.cfg.latency;
        cx.wake_at(when);
        self.out.push_back(Output {
            data,
            when,
            pipe: frame.pipe + 1,
        });
        self.frames.push(frame);
    }
}
impl Target for Core {
    fn read(&mut self, _: &mut Ctx, addr: u32) -> Option<u32> {
        let offset = addr.checked_sub(self.window())? as usize;
        hw::regmap::lookup(r::QCE, offset).map(|_| self.value(offset))
    }
    fn write(&mut self, _: &mut Ctx, addr: u32, v: u32, mask: u32) -> bool {
        let Some(o) = addr.checked_sub(self.window()) else {
            return false;
        };
        self.set(o as usize, self.value(o as usize) & !mask | v & mask)
    }
    fn consume(&mut self, cx: &mut Ctx, pipe: u8, bytes: &[u8], flags: Flags) -> bool {
        let Some(mut frame) = self.active.take() else {
            return false;
        };
        frame.input.extend(bytes);
        frame.pipe = pipe;
        if flags.contains(Flags::EOT) {
            if !flags.contains(Flags::NWD) {
                self.violations += 1;
            }
            self.enqueue(cx, frame);
        } else {
            self.active = Some(frame);
        }
        true
    }
    fn produce(&mut self, cx: &mut Ctx, pipe: u8, dst: &mut [u8]) -> Option<Produced> {
        let front = self.out.front_mut()?;
        if front.pipe != pipe || front.when > cx.now() || self.inj == Some(Injection::Hold) {
            return None;
        }
        let mut bytes = dst.len().min(front.data.len());
        if self.inj == Some(Injection::Short) {
            self.inj = None;
            bytes = bytes.saturating_sub(1);
        }
        for (out, v) in dst.iter_mut().zip(front.data.drain(..bytes)) {
            *out = v;
        }
        let eot = front.data.is_empty();
        if eot {
            self.out.pop_front();
        }
        Some(Produced { bytes, eot })
    }
}
/// Integrated core and BAM model. The register aperture begins at
/// zero. The physical base used in BAM commands is configured separately.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    /// Paired DMA provider.
    pub bam: BamModel<Core>,
}
impl Model {
    /// Reset state.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(BAM + 0x40000),
            bam: BamModel::new(cfg.bam, Core::new(cfg)),
        }
    }
    /// Current hardware properties.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Queue a synthetic completion for the next request.
    pub fn respond(&mut self, reply: Response) {
        self.bam.target.scripts.push_back(reply);
    }
    /// Recorded frames, including erratum workarounds.
    pub fn frames(&self) -> &[Frame] {
        &self.bam.target.frames
    }
    /// Inconsistent pipe selection, size, missing script or missing flags.
    pub const fn violations(&self) -> usize {
        self.bam.target.violations
    }
    /// Add a device fault.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Bam(f) => self.bam.inject(f),
            _ => self.bam.target.inj = Some(f),
        }
    }
    /// Clear active stalls.
    pub fn release(&mut self) {
        self.bam.release();
        self.bam.target.inj = None;
    }
    /// Simulate removal of both windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.bam.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if o >= BAM {
            self.bam.mmio_read(cx, o - BAM, Width::W32) as u32
        } else {
            self.bam.target.value(o)
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if o >= BAM {
            self.bam.mmio_write(cx, o - BAM, Width::W32, u64::from(v));
        } else if !self.bam.target.set(o, v) {
            self.bam.target.violations += 1;
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.bam.irq_asserted())
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        self.bam.service(cx);
        self.bam
            .target
            .out
            .front()
            .map(|o| o.when)
            .filter(|&at| at > cx.now())
    }
}

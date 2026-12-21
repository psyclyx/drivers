//! Read-only firmware memory, independently updated records and sleep clock.
#![forbid(unsafe_code)]
use hw::{RegInfo, RegMap, time::NSEC_PER_SEC};
use qcom_rpm_stats::regs::{DIRECTORY, IMEM, MASTERS, MPM2, RECORDS, RPM_OFFSET, RPMH_OFFSET};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Model sleep record aperture.
pub const SLEEP_BASE: usize = 0x100;
/// Model master slots.
pub const MASTER_BASE: usize = 0x1000;
/// Model boot time markers.
pub const BOOT_BASE: usize = 0x7000;
/// Model MPM2 counter.
pub const CLOCK_BASE: usize = 0x8000;
/// Combined model map.
pub fn map() -> RegMap {
    static MAP: std::sync::LazyLock<Vec<RegInfo>> = std::sync::LazyLock::new(|| {
        [
            (0, DIRECTORY),
            (SLEEP_BASE, RECORDS),
            (MASTER_BASE, MASTERS),
            (BOOT_BASE, IMEM),
            (CLOCK_BASE, MPM2),
        ]
        .into_iter()
        .flat_map(|(base, map)| {
            map.iter().map(move |r| RegInfo {
                offset: base + r.offset,
                ..*r
            })
        })
        .collect()
    });
    &MAP
}
/// Boot counter and directory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Sleep counter frequency.
    pub hz: u32,
    /// Initial clock value.
    pub start: u32,
    /// Sleep record offset reported by the directory.
    pub offset: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            hz: 32768,
            start: 7,
            offset: SLEEP_BASE as u32,
        }
    }
}
/// Hardware condition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Increment the specified word after the next read.
    Change(usize),
    /// Change the sleep clock at each access.
    Unstable,
    /// Halt the sleep clock at zero.
    Zero,
}

/// One virtual device containing five separate reader apertures.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    mem: Vec<u32>,
    fault: Option<Injection>,
    unstable: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Initialize empty firmware tables.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut mem = vec![0; CLOCK_BASE / 4];
        mem[RPM_OFFSET.offset / 4] = cfg.offset;
        mem[RPMH_OFFSET.offset / 4] = cfg.offset;
        Self {
            presence: Presence::new(CLOCK_BASE + 4),
            cfg,
            mem,
            fault: None,
            unstable: 0,
        }
    }
    /// Boot conditions.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Populate firmware-owned words before a snapshot.
    pub fn load(&mut self, off: usize, words: &[u32]) -> bool {
        if off & 3 != 0 {
            return false;
        }
        let Some(dst) = self
            .mem
            .get_mut(off / 4..)
            .and_then(|tail| tail.get_mut(..words.len()))
        else {
            return false;
        };
        dst.copy_from_slice(words);
        true
    }
    /// Change the record while the reader is sampling or stall SCLK.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    /// Remove all apertures.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if o == CLOCK_BASE {
            return match self.fault {
                Some(Injection::Zero) => 0,
                Some(Injection::Unstable) => {
                    self.unstable = self.unstable.wrapping_add(1);
                    self.unstable
                }
                _ => self.cfg.start.wrapping_add(
                    (u128::from(cx.now().as_nanos()) * u128::from(self.cfg.hz)
                        / u128::from(NSEC_PER_SEC)) as u32,
                ),
            };
        }
        let word = self.mem[o / 4];
        if self.fault == Some(Injection::Change(o)) {
            self.mem[o / 4] = word.wrapping_add(1);
            self.fault = None;
        }
        word
    }
    fn write_dword(&mut self, _: &mut Ctx, _: usize, _: u32) {}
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
        false
    }
}

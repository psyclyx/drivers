//! Public diagnostic pages and a simulated trusted OS endpoint.
#![forbid(unsafe_code)]
use hw::BusAddr;
use qcom_tzlog::{
    Config, Features, Source,
    features::{EXPORT, PROTECTION, REGISTER, STATUS},
    shared::ENVELOPE,
};
use scm::{Reply, Request};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Length of each synthetic region.
pub const SIZE: usize = 512;
/// First byte of the synthetic monitor ring.
pub const RING: usize = 320;

/// Simulated source and firmware capabilities.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Register layout.
    pub source: Source,
    /// Synthetic firmware feature response.
    pub features: Features,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            source: Source::Monitor,
            features: Features {
                version: 0x100_0000,
                diag: (9 << 22) | (2 << 12),
                sealed: false,
            },
        }
    }
}
impl ModelConfig {
    /// Matching host mapping.
    pub const fn host(self) -> Config {
        Config {
            source: self.source,
            features: self.features,
            bytes: SIZE,
        }
    }
}
/// Report corruption for parser and unstable-producer tests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Bad CPU count.
    Cpus(u32),
    /// Change the log offset.
    Ring(u32),
    /// Advance the producer when the last word of the page is read.
    Race,
}
/// Read-only page with two synthetic cores.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    page: [u8; SIZE],
    race: bool,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
fn put(buf: &mut [u8], off: usize, n: u32) {
    buf[off..off + 4].copy_from_slice(&n.to_le_bytes());
}
impl Model {
    /// Generate independent monitor and hypervisor layouts.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut page = [0; SIZE];
        let fw = cfg.features;
        if cfg.source == Source::Monitor {
            for (i, value) in [
                0x545a_0001,
                3 << 16,
                2,
                40,
                56,
                136,
                156,
                RING as u32,
                (SIZE - RING) as u32,
                248,
            ]
            .into_iter()
            .enumerate()
            {
                put(&mut page, i * 4, value);
            }
            page[40..48].copy_from_slice(b"\x03host   ");
            page[48] = 255;
            let cpu = if fw.version >= 0x80_0000 { 96 } else { 80 };
            put(&mut page, cpu, 21);
            put(&mut page, cpu + 4, 19);
            put(&mut page, cpu + 8, 9);
            put(&mut page, cpu + 12, 7);
            put(&mut page, cpu + 16, 3);
            put(&mut page, cpu + 20, 1);
            put(&mut page, 144, 2);
            put(&mut page, 148, 14);
            put(&mut page, 152, 1);
            put(&mut page, 156, 0x10002);
            put(&mut page, 160, 35);
            page[164..168].copy_from_slice(b"test");
            put(&mut page, 180, 210);
            if fw.version >= 0x100_0000 {
                put(&mut page, 184, 9);
            } else {
                put(&mut page, 188, 9);
                put(&mut page, 192, 1);
            }
            put(&mut page, 256, 5);
            put(&mut page, 260, 6);
            put(&mut page, RING - 4, if fw.wide() { 5 } else { 5 << 16 });
            page[RING..RING + 5].copy_from_slice(b"ready");
        } else {
            for (i, value) in [0x4859_0001, 2, 96, 4 << 16, 416, 23, 1, 2, 3, 4]
                .into_iter()
                .enumerate()
            {
                put(&mut page, i * 4, value);
            }
            page[96..100].copy_from_slice(b"done");
        }
        Self {
            cfg,
            presence: Presence::new(SIZE),
            page,
            race: false,
        }
    }
    /// Simulated source and version.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Firmware page for malformed-input tests.
    pub fn image(&self) -> &[u8; SIZE] {
        &self.page
    }
    /// Inject a page corruption or race.
    pub fn inject(&mut self, f: Fault) {
        let monitor = self.cfg.source == Source::Monitor;
        match f {
            Fault::Cpus(n) => put(&mut self.page, if monitor { 8 } else { 4 }, n),
            Fault::Ring(n) => put(&mut self.page, if monitor { 28 } else { 8 }, n),
            Fault::Race => self.race = true,
        }
    }
    /// Remove the mapping.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if self.race && off == SIZE - 4 {
            self.race = false;
            if self.cfg.source == Source::Monitor {
                put(
                    &mut self.page,
                    RING - 4,
                    if self.cfg.features.wide() { 6 } else { 6 << 16 },
                );
            } else {
                put(&mut self.page, 12, 5 << 16);
            }
        }
        u32::from_le_bytes(self.page[off..off + 4].try_into().unwrap())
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
/// Simulated firmware replies for `qcom_scm_model::Model::respond_with`.
pub fn reply(fw: Features, cx: &mut Ctx, r: &Request) -> Option<Reply> {
    if *r == scm::service::feature(10) {
        return Some(Reply([u64::from(fw.version), 0, 0]));
    }
    if *r == scm::service::feature(6) {
        return Some(Reply([u64::from(fw.diag), 0, 0]));
    }
    let a = r.words();
    match r.command {
        PROTECTION => {
            assert_eq!(r.arginfo(), 0);
            Some(Reply([u64::from(fw.sealed), 0, 0]))
        }
        STATUS => {
            assert_eq!(r.arginfo(), 0);
            Some(Reply([if fw.sealed { 1 } else { 2 }, 0, 0]))
        }
        REGISTER => {
            assert_eq!(r.arginfo(), 0x22);
            assert_eq!(a[1] as usize, fw.application_bytes());
            let base = BusAddr(a[0]);
            assert_eq!(cx.read_u32_le(base), 0);
            if !fw.sealed {
                if fw.wide() {
                    cx.write(base.offset(8), b"open");
                    cx.write_u32_le(base.offset(4), 4);
                } else {
                    cx.write(base.offset(4), b"open");
                    cx.write_u32_le(base, 4 << 16);
                }
            }
            Some(Reply::default())
        }
        EXPORT => {
            if fw.selective() {
                assert_eq!(r.arginfo(), 0x24);
                assert!(a[3] <= 1);
            } else {
                assert_eq!(r.arginfo(), 0x23);
            }
            assert!(fw.sealed && a[2] <= 1);
            let base = BusAddr(a[0]);
            assert!(a[1] >= ENVELOPE as u64 + 4);
            cx.write_u32_le(base, 1);
            cx.write_u32_le(base.offset(8), 4);
            cx.write_u32_le(base.offset(ENVELOPE as u64), 0x5f20_4b3a);
            Some(Reply::default())
        }
        _ => None,
    }
}

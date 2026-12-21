//! Monitor configuration model.
use crate::Service;
use exynos_dbgc::{
    Plugin,
    plugins::{ELD, S2D},
};
use sim::Ctx;
/// State for lockup and scan service tests. Other services use loopback.
#[derive(Default)]
pub struct Plugins {
    /// Watchdog enabled.
    pub enabled: bool,
    /// Monitor interval.
    pub interval: u32,
    /// Samples per warning.
    pub warnings: u32,
    /// Samples per detection.
    pub limit: u32,
    /// Online CPU mask.
    pub online: u32,
    /// Assigned counter per CPU.
    pub counters: [Option<u8>; 32],
    /// Scan service enabled.
    pub scan: bool,
    /// Scan block mask.
    pub blocks: u64,
    /// Omit general registers.
    pub omit: bool,
}
impl Service for Plugins {
    fn execute(&mut self, _: &mut Ctx, p: Plugin, words: &mut [u32]) -> bool {
        match p {
            ELD => match words[0] {
                0 => self.enabled = words[1] != 0,
                1 => words[1] = u32::from(self.enabled),
                2 => self.interval = words[1],
                3 => self.warnings = words[1],
                4 => self.limit = words[1],
                5 => {
                    self.interval = words[1];
                    self.warnings = words[2];
                    self.online = words[3];
                }
                6 if words[1] < 32 => self.online |= 1 << words[1],
                7 if words[1] < 32 => self.online &= !(1 << words[1]),
                11 if words[1] < 32 => {
                    self.counters[words[1] as usize] = (words[2] != 0).then_some(words[3] as u8);
                }
                _ => return false,
            },
            S2D => match words[0] {
                1 => self.blocks = if words[1] != 0 { u64::MAX } else { 0 },
                2 => {
                    words[1] = self.blocks as u32;
                    words[2] = (self.blocks >> 32) as u32;
                }
                3 => self.scan = words[1] != 0,
                4 => words[1] = u32::from(self.scan),
                5 if words[2] < 64 => {
                    let bit = 1 << words[2];
                    self.blocks = (self.blocks & !bit) | if words[1] != 0 { bit } else { 0 };
                }
                6 => self.omit = words[1] != 0,
                7 => words[1] = u32::from(self.omit),
                _ => return false,
            },
            _ => {}
        }
        true
    }
}

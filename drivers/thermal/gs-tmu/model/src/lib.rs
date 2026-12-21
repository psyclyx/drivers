//! Thermal plugin simulator with trip hysteresis, residency latching
//! and shared pending-register models.
#![forbid(unsafe_code)]
use gs_acpm_model::Service;
use gs_tmu::irq::{Layout, OLD_PENDING, PENDING};
use hw::{Diag, Kind, Sleep};
use ipc::Rpc;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Firmware thermal zone.
#[derive(Default)]
pub struct Sensor {
    /// Zone temperature.
    pub celsius: u8,
    /// Seven probe measurements.
    pub probes: [u8; 7],
    /// Extra status flags.
    pub status: u8,
    /// Requested clock speed.
    pub frequency: u32,
    /// Trip configuration.
    pub thresholds: [u8; 8],
    /// Hysteresis deltas.
    pub hysteresis: [u8; 8],
    /// Enabled interrupts.
    pub mask: u8,
    /// Pending trip bits.
    pub pending: u8,
    /// Trip counters.
    pub counts: [u64; 8],
    /// Firmware monitoring enabled.
    pub enabled: bool,
    /// Sample the temperature but suppress trip processing.
    pub trips_paused: bool,
    /// Active statistics latch.
    pub frozen: bool,
    /// Inject time in each temperature range.
    pub ticks: [u64; 9],
    /// Maximum and minimum temperature records.
    pub extremes: [(u8, u64); 2],
    /// Programmed policy.
    pub policy: u64,
    /// MPMM release and throttle thresholds programmed by the host.
    pub mpmm_levels: [u16; 2],
    /// Per-CPU MPMM enables, relative to the first CPU in this zone.
    pub mpmm_enabled: u8,
    /// Number of thermal residency limits.
    pub limits: u32,
    hot: u8,
    emulated: u8,
    buckets: u64,
    period: u32,
    settings: BTreeMap<(u8, u8), u64>,
}
impl Sensor {
    /// Apply a physical sample. Collect rising edges until acknowledged.
    pub fn sample(&mut self, celsius: u8) {
        self.celsius = celsius;
        if !self.enabled || self.trips_paused {
            return;
        }
        for i in 0..8 {
            let bit = 1 << i;
            if self.mask & bit == 0 {
                continue;
            }
            if celsius >= self.thresholds[i] {
                if self.hot & bit == 0 {
                    self.pending |= bit;
                    self.counts[i] += 1;
                }
                self.hot |= bit;
            } else if celsius <= self.thresholds[i].saturating_sub(self.hysteresis[i]) {
                self.hot &= !bit;
            }
        }
    }
}
/// Plugin transport usable standalone or through the ACPM model.
pub struct Plugin {
    /// Per-zone state.
    pub sensors: Vec<Sensor>,
    /// Requests recorded before servicing.
    pub log: Vec<[u32; 4]>,
    /// Return a status for one zero-based request.
    pub fail: Option<(usize, u8)>,
    /// Firmware implements TRIP_CONTROL. Old versions return ERR_REQ_TYPE.
    pub trip_control: bool,
    /// Suppress further replies.
    pub gone: bool,
    /// Application processor power state.
    pub suspended: bool,
    /// Wake reason on resume.
    pub wake: u64,
    regs: BTreeMap<(u8, u16), u32>,
}
impl Plugin {
    /// Start all zones at rest.
    pub fn new(zones: u8) -> Self {
        Self {
            sensors: (0..zones).map(|_| Sensor::default()).collect(),
            log: Vec::new(),
            fail: None,
            trip_control: true,
            gone: false,
            suspended: false,
            wake: 0,
            regs: BTreeMap::new(),
        }
    }
    fn request(&mut self, cmd: [u32; 4]) -> [u32; 4] {
        let [op, idx, id, sub] = cmd[1].to_le_bytes();
        let header = u32::from_le_bytes([op, 0, id, 0]);
        let mut data = 0u64;
        let mut temp = 0;
        let mut status = 0;
        let x = u64::from(cmd[2]) | (u64::from(cmd[3]) << 32);
        self.log.push(cmd);
        if let Some((index, code)) = self.fail
            && index + 1 == self.log.len()
        {
            return [0, header | (u32::from(code) << 8), 0, 0];
        }
        let Some(zone) = self.sensors.get_mut(usize::from(id)) else {
            return [0, header | 0x300, 0, 0];
        };
        match op {
            1 => status = 3,
            2 => {
                temp = if zone.emulated == 0 {
                    zone.celsius
                } else {
                    zone.emulated
                };
                let mut bytes = [zone.status; 8];
                bytes[1..].copy_from_slice(&zone.probes);
                data = u64::from_le_bytes(bytes);
            }
            4 | 8 => self.suspended = true,
            0x10 => {
                self.suspended = false;
                data = self.wake;
            }
            0x11 => zone.thresholds = x.to_le_bytes(),
            0x12 => zone.mask = x as u8,
            0x13 => zone.enabled = x != 0,
            0x14 => zone.pending = 0,
            0x15 => zone.emulated = x as u8,
            0x16 => zone.hysteresis = x.to_le_bytes(),
            0x17 => zone.policy = x,
            0x18 => data = u64::from(zone.frequency) << 8,
            0x21 if x < 8 => data = zone.counts[x as usize],
            0x22 => zone.counts.fill(0),
            0x38 | 0x39 if idx == 0 && sub == 0 && u16::try_from(x).is_ok() => {
                zone.mpmm_levels[usize::from(op - 0x38)] = x as u16;
            }
            0x40 if sub == 0 && x == 0 => zone.mpmm_enabled = idx,
            0x1a if !self.trip_control => return [0, header | (2 << 8), 0, 0],
            0x1a if x <= 1 => zone.trips_paused = x == 0,
            0x19 | 0x20 | 0x24 | 0x26 | 0x28 | 0x29 | 0x36 => {
                zone.settings.insert((op, idx), x);
            }
            0x25 | 0x27 | 0x37 => data = *zone.settings.get(&(op - 1, idx)).unwrap_or(&0),
            0x30 => zone.ticks.fill(0),
            0x31 => zone.limits = cmd[2],
            0x32 => data = u64::from(zone.limits),
            0x33 => zone.buckets = x,
            0x34 => data = zone.buckets,
            0x35 => match sub {
                0 if zone.frozen && idx < 9 => data = zone.ticks[usize::from(idx)],
                1 | 2 if zone.frozen => (temp, data) = zone.extremes[usize::from(sub) - 1],
                3 => zone.frozen = true,
                4 => zone.frozen = false,
                _ => status = 0xff,
            },
            0x41 => zone.period = cmd[2],
            0x42 => data = u64::from(zone.period) << 8,
            0xfe => data = u64::from(*self.regs.get(&(idx, x as u16)).unwrap_or(&0)) << 8,
            0xff => {
                self.regs.insert((idx, x as u16), (x >> 16) as u32);
            }
            _ => status = 2,
        }
        [
            0,
            header | (u32::from(temp) << 24) | (status << 8),
            data as u32,
            (data >> 32) as u32,
        ]
    }
}
impl Service for Plugin {
    fn execute(&mut self, _: u8, words: &mut [u32]) -> bool {
        if self.gone || words.len() != 4 {
            return false;
        }
        let result = self.request(words[..].try_into().unwrap());
        words.copy_from_slice(&result);
        true
    }
}
impl Rpc<4> for Plugin {
    type Error = Kind;
    fn call<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        cmd: [u32; 4],
    ) -> impl core::future::Future<Output = Result<[u32; 4], Kind>> {
        core::future::ready(if self.gone {
            Err(Kind::Gone)
        } else {
            Ok(self.request(cmd))
        })
    }
}
/// Interrupt a direct thermal RPC before or after the firmware acts.
pub type Interrupted<'a> = ipc_model::Interrupted<'a, Plugin>;
/// Layout and pending causes when firmware hands the block to the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Hardware register layout.
    pub layout: Layout,
    /// Pending interrupts per probe.
    pub pending: [u32; 16],
}
impl ModelConfig {
    /// A quiescent thermal monitor.
    pub const fn new(layout: Layout) -> Self {
        Self {
            layout,
            pending: [0; 16],
        }
    }
}
/// Interrupt register failures, independent of the firmware mailbox.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Each set bit makes one probe's register inaccessible.
    Unreadable(u16),
}
/// Thermal block with per-probe IRQ sources.
pub struct Block {
    presence: Presence,
    cfg: ModelConfig,
    inaccessible: u16,
    /// Latched probe causes.
    pub pending: [u32; 16],
}
impl Block {
    /// Attach the interrupt window.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(0x800),
            cfg,
            inaccessible: 0,
            pending: cfg.pending,
        }
    }
    /// Initial layout and pending causes.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Isolate the selected probes or restore all readable registers.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.inaccessible = fault.map_or(0, |Fault::Unreadable(mask)| mask);
    }
    /// Remove the MMIO window. The firmware plugin has a separate lifetime.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Block {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        let (base, stride) = match self.cfg.layout {
            Layout::Zuma => (PENDING.offset, 64),
            Layout::Legacy => (OLD_PENDING.offset, 80),
        };
        if o < base || !(o - base).is_multiple_of(stride) {
            return 0;
        }
        let index = (o - base) / stride;
        if index < self.pending.len() && self.inaccessible & (1 << index) != 0 {
            return u32::MAX;
        }
        self.pending.get(index).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, _: &mut Ctx, _: usize, _: u32) {
        panic!("AP must clear IRQ through firmware")
    }
}
impl Device for Block {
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
        self.presence.is_present() && (self.pending.iter().any(|v| *v != 0))
    }
}

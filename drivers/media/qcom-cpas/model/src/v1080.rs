//! Titan 1080 model: three Q-channels, two NoCs with level sideband
//! inputs, one slave error record each and the UBWC codec status words.
//! No traffic is arbitrated.
use core::time::Duration;
use hw::{Instant, Reg, time::us};
use qcom_cpas::v1080::{CAMERA_VERSION, CPAS_VERSION, Noc, Source, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Offsets of the real-time and the offline NoC. The top is at zero.
pub const NOCS: [usize; 2] = [0x1_0000, 0x2_0000];
/// Combined aperture.
pub const SIZE: usize = 0x3_0000;

const CHANNELS: [(Reg<u32>, Reg<u32>); 3] = [
    (r::RT_CTRL, r::RT_STATUS),
    (r::NRT_CTRL, r::NRT_STATUS),
    (r::PDX_CTRL, r::PDX_STATUS),
];

/// Identity and timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Camera revision.
    pub camera: u32,
    /// CPAS revision.
    pub cpas: u32,
    /// Both capability words.
    pub features: [u32; 2],
    /// Answer time of a Q-channel.
    pub answer: Duration,
    /// The channels come up on their own with the power domain.
    pub awake: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            camera: CAMERA_VERSION,
            cpas: CPAS_VERSION,
            features: [0; 2],
            answer: us(300),
            awake: true,
        }
    }
}

/// Interventions.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// This channel ignores requests.
    Stuck(usize),
    /// This channel needs its request bit to toggle before it goes idle.
    Sticky(usize),
    /// A slave error with these logger words.
    Slave(Noc, [u32; 8]),
    /// A codec reports this status.
    Codec(Noc, Source, u32),
    /// Sideband enables of this NoC do not latch.
    Discard(Noc),
    /// Remove the lasting faults.
    Recover,
}

/// Top and both NoCs.
pub struct Cpas1080Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    due: [Option<(Instant, u32)>; 3],
    stuck: [bool; 3],
    sticky: [bool; 3],
    discard: [bool; 2],
}
impl Cpas1080Model {
    /// Powered part.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(SIZE),
            regs: vec![0; SIZE / 4],
            due: [None; 3],
            stuck: [false; 3],
            sticky: [false; 3],
            discard: [false; 2],
        };
        m.power();
        m
    }
    /// Power cycle by the domain.
    pub fn power(&mut self) {
        self.regs.fill(0);
        self.due = [None; 3];
        for (reg, v) in [
            (r::CAMERA, self.cfg.camera),
            (r::CPAS, self.cfg.cpas),
            (r::CAPABILITIES, self.cfg.features[0]),
            (r::CAPABILITIES1, self.cfg.features[1]),
        ] {
            self.regs[reg.offset / 4] = v;
        }
        for (_, status) in CHANNELS {
            self.regs[status.offset / 4] = u32::from(self.cfg.awake);
        }
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Which channels accept traffic.
    #[must_use]
    pub fn channels(&self) -> [bool; 3] {
        CHANNELS.map(|(_, s)| self.regs[s.offset / 4] & 1 != 0)
    }
    /// A register of one NoC.
    #[must_use]
    pub fn word(&self, noc: Noc, offset: usize) -> u32 {
        self.regs[(NOCS[noc as usize] + offset) / 4]
    }
    fn word_mut(&mut self, noc: Noc, offset: usize) -> &mut u32 {
        &mut self.regs[(NOCS[noc as usize] + offset) / 4]
    }
    /// Inject a fault or an error.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Stuck(n) => self.stuck[n] = true,
            Fault::Sticky(n) => self.sticky[n] = true,
            Fault::Discard(noc) => self.discard[noc as usize] = true,
            Fault::Recover => {
                self.stuck = [false; 3];
                self.sticky = [false; 3];
                self.discard = [false; 2];
            }
            Fault::Slave(noc, words) => {
                if self.word(noc, r::ERR_VALID.offset) == 0 {
                    for (i, w) in words.into_iter().enumerate() {
                        *self.word_mut(noc, r::ERR_LOG.at(i, 4).offset) = w;
                    }
                    *self.word_mut(noc, r::ERR_VALID.offset) = 1;
                }
            }
            Fault::Codec(noc, source, status) => {
                *self.word_mut(noc, source.row().status) |= status;
            }
        }
    }
    /// Inputs of sources that are enabled and have a status.
    /// SM8850 also shows three inputs up that nobody arms.
    fn inputs(&self, noc: Noc) -> u32 {
        let idle = if noc == Noc::RealTime { 0x1110 } else { 0 };
        noc.sources().iter().fold(idle, |bits, s| {
            let row = s.row();
            let on = self.word(noc, row.enable) != 0 && self.word(noc, row.status) != 0;
            bits | if on { row.input } else { 0 }
        })
    }
    fn noc_write(&mut self, noc: Noc, offset: usize, v: u32) {
        if offset == r::SBM_ENABLE.offset && self.discard[noc as usize] {
            return;
        }
        for s in noc.sources() {
            let row = s.row();
            if offset == row.status {
                return;
            }
            if offset == row.clear {
                if v != 0 {
                    *self.word_mut(noc, row.status) = 0;
                    if s.is_slave() {
                        for i in 0..8 {
                            *self.word_mut(noc, r::ERR_LOG.at(i, 4).offset) = 0;
                        }
                    }
                }
                return;
            }
        }
        *self.word_mut(noc, offset) = v;
    }
}
impl DwordRegs for Cpas1080Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        for noc in Noc::ALL {
            if off == NOCS[noc as usize] + r::SBM_STATUS.offset {
                return self.inputs(noc);
            }
        }
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        for noc in Noc::ALL.into_iter().rev() {
            if let Some(offset) = off.checked_sub(NOCS[noc as usize]) {
                self.noc_write(noc, offset, v);
                return;
            }
        }
        if off == r::IPE_POWER.offset || off == r::OFE_POWER.offset {
            self.regs[off / 4] = v;
            return;
        }
        for (n, (ctrl, _)) in CHANNELS.into_iter().enumerate() {
            if off == ctrl.offset {
                self.regs[off / 4] = v;
                if v & 1 != 0 {
                    self.sticky[n] = false;
                }
                if !self.stuck[n] && !self.sticky[n] {
                    let at = cx.now() + self.cfg.answer;
                    self.due[n] = Some((at, v & 1));
                    cx.wake_at(at);
                }
            }
        }
    }
}
impl Device for Cpas1080Model {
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
        for (due, (_, status)) in self.due.iter_mut().zip(CHANNELS) {
            if let Some((at, v)) = *due
                && at <= cx.now()
            {
                self.regs[status.offset / 4] = v;
                *due = None;
            }
        }
        self.due.iter().flatten().map(|d| d.0).min()
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && Noc::ALL
                .iter()
                .any(|n| self.inputs(*n) & self.word(*n, r::SBM_ENABLE.offset) != 0)
    }
}

//! Register-level CS40L26/27 model with a synthetic HALO runtime.
#![forbid(unsafe_code)]
use cirrus_dsp::{Firmware, Layout, Register, wire::Region};
use cirrus_dsp_model::{Memory, Registers, Target};
use cs40l26::{
    Config, Limits, Part, Revision,
    asp::{Format, Path, Stream},
    regs::{
        BST_DCM_CTL, BST_IPK_CTL, DEVID, DIGPWM_CONFIG2, DSP_VIRTUAL1_MBOX_1,
        DSP1_CCM_CORE_CONTROL, DSP1_XMEM_UNPACKED24_0, ERROR_RELEASE, GLOBAL_SAMPLE_RATE,
        IRQ1_EINT_1, IRQ1_EINT_2, IRQ1_MASK_1, IRQ1_MASK_2, IRQ1_STATUS, NG_CONFIG, REVID,
        SPKMON_VMON_DEC_OUT_DATA, TEST_KEY_CTRL, VBST_CTL_1, VBST_CTL_2, VPBR_CONFIG,
    },
    wire::{Brownout, Trim, Watchdog},
    wseq::Op,
};
use image::{MBOX, PM, QUEUE, ROOT, SLOTS, VIBE, x};
pub mod image;
/// Synthetic client.
pub const CLIENT: i2c::Client = i2c::Client::new(i2c::Addr::new(0x31));
/// Synthetic PCM format.
pub const STREAM: Stream = Stream {
    format: Format::I2s,
    rate_hz: 48_000,
    width: 32,
    word: 24,
    slots: 2,
    rx: [1, 0],
    invert_bclk: false,
    invert_frame: false,
    path: Path::Dsp,
    attenuation: None,
};
/// Synthetic configuration for a modeled actuator.
pub fn config() -> Config {
    let mut cfg = Config::new(Limits {
        peak_ua: 1_600_000,
        boost_uv: 7_750_000,
        clip_uv: 6_500_000,
        dcm: false,
        explicit: false,
    });
    cfg.gain = 45;
    cfg.asp_scale = 75;
    cfg.vp = Some(Brownout::linux(2_930_000));
    cfg.vbst = Some(Brownout::linux(500_000));
    cfg.watchdog = Some(Watchdog {
        threshold: 4,
        duration: 3,
        mute: true,
    });
    cfg.zero_cross = true;
    cfg.compensate_f0 = true;
    cfg.trim = Trim {
        f0: Some(0x0028_0000),
        redc: Some(0x0004_3200),
        q: None,
    };
    cfg.aux_gate.enable = true;
    cfg
}
/// Chip identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Device ID.
    pub device: u32,
    /// Silicon revision.
    pub revision: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            device: 0x0040_a260,
            revision: 0xb0,
        }
    }
}
/// Controllable hardware and firmware faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// ROM never runs.
    Boot,
    /// PM lock not granted.
    Lock,
    /// PM never reaches standby.
    Standby,
    /// Boost shorted at startup.
    Short,
    /// Ignore a register write.
    Drop(Register),
    /// Leave command pending without acknowledgement.
    Command(u32),
    /// Suppress I²S trigger event.
    NoStream,
    /// Ignore open wavetable requests.
    Count,
    /// Queue one notification.
    Event(u32),
    /// Assert hardware status bits.
    Irq(u32, u32),
    /// Supply the next voltage monitor output.
    Monitor {
        /// Decimator, low 24 bits.
        raw: u32,
        /// Set the sticky overflow flag.
        overflow: bool,
    },
    /// Customize the maintenance inductance result.
    Inductance {
        /// Zero samples before reporting the value.
        empty: u8,
        /// Raw SVC estimate.
        value: u32,
    },
    /// Clear persistent fault injection.
    Clear,
}

/// Synthetic haptic device with independently modeled PM and mailbox effects.
pub struct Haptic {
    cfg: ModelConfig,
    /// Register memory and access log.
    pub mem: Memory,
    /// Commands accepted by the mailbox.
    pub commands: Vec<u32>,
    /// Count of invalid key accesses or malformed sequence replays.
    pub violations: usize,
    /// Trigger word currently playing.
    pub playing: Option<u32>,
    /// ASP started.
    pub streaming: bool,
    part: Part,
    app: bool,
    fault: Option<Fault>,
    key: u8,
    entries: Vec<u32>,
    estimate: Option<(u8, u32)>,
}
impl Haptic {
    /// Reset with ROM ready and all interrupts masked.
    pub fn new(cfg: ModelConfig) -> Self {
        let part = Part::decode(cfg.device, cfg.revision).unwrap_or(Part {
            device: 0x0040_a260,
            revision: Revision::B0,
        });
        let mut mem = Memory::default();
        let rom = part.rom();
        for (r, v) in [
            (DEVID, cfg.device),
            (REVID, cfg.revision),
            (GLOBAL_SAMPLE_RATE, 3),
            (IRQ1_MASK_1, u32::MAX),
            (IRQ1_MASK_2, u32::MAX),
            (rom.halo, 2),
            (rom.state, 2),
            (rom.timeouts.at(6, 4), 8192),
            (rom.vibegen, 8192),
            (BST_DCM_CTL, 1),
            (VBST_CTL_1, 23),
            (VBST_CTL_2, 1),
            (VPBR_CONFIG, 0xa500_0000),
        ] {
            mem.set(r, v);
        }
        for (i, v) in [12, 117, 1, 8, 118, 1, 10, 119, 4].into_iter().enumerate() {
            mem.set(DSP1_XMEM_UNPACKED24_0.at(8192 + i, 4), v);
        }
        for (i, v) in [256, 80, 0x0080_0050, 0x0100, 0x0064_0100, 0]
            .into_iter()
            .enumerate()
        {
            mem.set(DSP1_XMEM_UNPACKED24_0.at(8192 + 117 + i, 4), v);
        }
        Self {
            cfg,
            mem,
            part,
            app: false,
            fault: None,
            key: 0,
            entries: Vec::new(),
            estimate: None,
            commands: Vec::new(),
            violations: 0,
            playing: None,
            streaming: false,
        }
    }
    /// Populate the synthetic ROM test directory before handoff.
    pub fn resident(&mut self, firmware: Firmware<'_>) {
        for r in firmware.regions() {
            if let Region::Ram {
                space,
                offset,
                bytes,
            } = r.unwrap()
            {
                let first = Layout::Cs40l26
                    .register(space, offset, 0, bytes.len())
                    .unwrap();
                for (i, b) in bytes.as_chunks::<4>().0.iter().enumerate() {
                    self.mem.set(first.at(i, 4), u32::from_be_bytes(*b));
                }
            }
        }
        self.launch();
    }
    /// Reset identity.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Clipping test key currently unlocked.
    pub const fn unlocked(&self) -> bool {
        self.key == 2
    }
    /// Inject a hardware condition without generating host traffic.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Event(v) => self.post(v),
            Fault::Irq(a, b) => {
                self.raise(IRQ1_EINT_1, a);
                self.raise(IRQ1_EINT_2, b);
            }
            Fault::Monitor { raw, overflow } => self.mem.set(
                SPKMON_VMON_DEC_OUT_DATA,
                raw & 0x00ff_ffff | (u32::from(overflow) << 31),
            ),
            Fault::Boot => self.mem.set(self.part.rom().halo, 0),
            Fault::Short => self.mem.set(ERROR_RELEASE, 4),
            Fault::Drop(reg) => self.mem.inject(cirrus_dsp_model::Fault::Drop(reg)),
            Fault::Clear => self.fault = None,
            _ => self.fault = Some(f),
        }
    }
    fn launch(&mut self) {
        self.app = true;
        self.mem.set(x(ROOT, 0), 2);
        self.mem.set(x(PM, 0), 3);
    }
    fn raise(&mut self, r: Register, v: u32) {
        self.mem.set(r, self.mem.get(r) | v);
    }
    fn post(&mut self, v: u32) {
        let put = self.mem.get(x(MBOX, 2));
        let next = if put == QUEUE + (SLOTS - 1) * 4 {
            QUEUE
        } else {
            put.wrapping_add(4)
        };
        if !(QUEUE..QUEUE + SLOTS * 4).contains(&put) || next == self.mem.get(x(MBOX, 3)) {
            self.mem.set(x(MBOX, 4), 1);
        } else {
            self.mem.set(Register::new(put as usize), v);
            self.mem.set(x(MBOX, 2), next);
        }
        self.raise(IRQ1_EINT_1, 1 << 31);
        if v == 0x0100_0000 {
            self.playing = None;
        }
    }
    // Execute the edited bus words after a simulated hibernation.
    fn restore(&mut self, offset: usize, words: usize) {
        let data: Vec<u8> = (0..words)
            .flat_map(|n| self.mem.get(x(PM, offset + n)).to_be_bytes())
            .collect();
        let mut pos = 0;
        let mut addr = 0u32;
        while let Ok(op) = Op::decode(&data[pos..]) {
            let value = match op {
                Op::End => return,
                Op::Full(r, v) => {
                    addr = r;
                    v
                }
                Op::Short(r, v) => {
                    addr = (addr & !255) | u32::from(r);
                    v
                }
                Op::Low(r, v) => {
                    addr = r;
                    self.mem.get(Register::new(r as usize)) & 0xffff_0000 | u32::from(v)
                }
                Op::High(r, v) => {
                    addr = r;
                    self.mem.get(Register::new(r as usize)) & 0xffff | u32::from(v) << 16
                }
            };
            self.mem.set(Register::new(addr as usize), value);
            pos += op.size();
        }
        self.violations += 1;
    }
    fn command(&mut self, v: u32) {
        self.commands.push(v);
        if self.fault == Some(Fault::Command(v)) {
            return;
        }
        self.mem.set(DSP_VIRTUAL1_MBOX_1, 0);
        let rom = self.part.rom();
        let pm = if self.app { x(PM, 0) } else { rom.state };
        let lock = if self.app {
            x(PM, 3)
        } else {
            rom.locks.at(2, 4)
        };
        match v {
            0x0200_0002 => self.mem.set(pm, 3),
            0x0200_0003 => {
                if self.app && self.mem.get(pm) == 0 {
                    self.restore(16, 84);
                    self.restore(112, 8);
                    self.post(0x0200_0002);
                }
                self.mem.set(
                    pm,
                    if self.fault == Some(Fault::Standby) {
                        3
                    } else {
                        2
                    },
                );
                self.mem.set(
                    lock,
                    if self.fault == Some(Fault::Lock) {
                        0
                    } else {
                        2
                    },
                );
            }
            0x0200_0004 => {
                self.mem.set(pm, 0);
                self.mem.set(lock, 0);
                for r in [
                    BST_IPK_CTL,
                    VBST_CTL_1,
                    DIGPWM_CONFIG2,
                    NG_CONFIG,
                    VPBR_CONFIG,
                    IRQ1_MASK_1,
                ] {
                    self.mem.set(r, 0);
                }
            }
            0x0200_0005 => self.mem.set(pm, 1),
            0x0300_0002 => {
                self.streaming = true;
                if self.fault != Some(Fault::NoStream) {
                    self.post(0x0100_0012);
                }
            }
            0x0300_0003 => {
                if self.streaming {
                    self.post(0x0100_0002);
                }
                self.streaming = false;
            }
            0x0300_0008 => {
                if self.fault != Some(Fault::Count) {
                    let cursor = self.mem.get(x(VIBE, 9));
                    let kind = self.mem.get(x(VIBE, 32 + cursor as usize)) & 255;
                    let words = self.mem.get(x(VIBE, 34 + cursor as usize))
                        + if kind == 10 { 5 } else { 3 };
                    self.entries.push(words);
                    self.update_count();
                }
            }
            0x0300_0009 => {
                self.entries.clear();
                self.update_count();
            }
            0x0500_0000 => {
                if self.playing.take().is_some() {
                    self.post(0x0100_0000);
                }
            }
            word if word >> 24 == 1 => {
                self.playing = Some(word);
                self.post(0x0100_0010);
            }
            0x0700_0004 if self.mem.get(DSP1_XMEM_UNPACKED24_0.at(4, 4)) >> 16 == 0x27 => {
                let measurement = match self.fault {
                    Some(Fault::Inductance { empty, value }) => (empty, value),
                    _ => (0, 0x1430),
                };
                self.mem.set(image::y(image::SVC, 1), 0);
                self.estimate = Some(measurement);
            }
            word if word >> 24 == 7 => {
                if word == 0x0700_0010 && self.mem.get(x(image::LS, 0)) == 1 {
                    self.mem.set(x(image::LS, 0), 0);
                }
                if word == 0x0700_0004 {
                    self.mem.set(image::y(image::SVC, 1), 0x1430);
                }
                let code = word & 31;
                self.post(0x0700_0010 | code);
                self.post(0x0700_0020 | code);
            }
            word if word >> 24 == 13 => {
                let i = (word & 255) as usize;
                if i < self.entries.len() {
                    let dst = 32 + 48 + self.entries[..i].iter().sum::<u32>() as usize;
                    let removed = self.entries.remove(i) as usize;
                    let following = self.entries[i..].iter().sum::<u32>() as usize;
                    for offset in 0..following {
                        let value = self.mem.get(x(VIBE, dst + removed + offset));
                        self.mem.set(x(VIBE, dst + offset), value);
                    }
                    self.update_count();
                }
            }
            _ => {}
        }
    }
    fn update_count(&mut self) {
        let words = self.entries.iter().sum::<u32>();
        self.mem.set(x(VIBE, 8), self.entries.len() as u32);
        self.mem.set(x(VIBE, 9), 48 + words);
        self.mem.set(x(VIBE, 10), 200u32.saturating_sub(words));
    }
}
impl Registers for Haptic {
    fn read(&mut self, r: Register) -> u32 {
        if let Some((empty, value)) = self.estimate
            && r == image::y(image::SVC, 1)
        {
            if empty == 0 {
                self.mem.set(r, value);
                self.estimate = None;
            } else {
                self.estimate = Some((empty - 1, value));
            }
        }
        if r == IRQ1_STATUS {
            self.mem.set(r, u32::from(self.irq_asserted()));
        }
        self.mem.read(r)
    }
    fn write(&mut self, r: Register, v: u32) {
        let old = self.mem.get(r);
        if !self.mem.commit(r, v) {
            return;
        }
        if r == DSP_VIRTUAL1_MBOX_1 {
            self.command(v);
        } else if r == DSP1_CCM_CORE_CONTROL {
            if v == 0x281 {
                self.launch();
            } else if v == 0x80 {
                self.app = false;
            }
        } else if r == IRQ1_EINT_1 || r == IRQ1_EINT_2 {
            self.mem.set(r, old & !v);
        } else if r == TEST_KEY_CTRL {
            self.key = match (self.key, v) {
                (_, 0x55) => 1,
                (1, 0xaa) => 2,
                _ => 0,
            };
        } else if r == DIGPWM_CONFIG2 && !self.unlocked() {
            self.violations += 1;
            self.mem.set(r, old);
        }
    }
    fn irq_asserted(&self) -> bool {
        (0..2)
            .any(|i| self.mem.get(IRQ1_EINT_1.at(i, 4)) & !self.mem.get(IRQ1_MASK_1.at(i, 4)) != 0)
    }
}
/// One synthetic chip with I²C framing and decoded MMIO access.
pub fn target() -> Target<Haptic> {
    Target::new(Haptic::new(ModelConfig::default()))
}
/// Single-client simulated bus.
pub fn bus() -> i2c_model::SimI2c {
    i2c_model::SimI2c::new(i2c_model::TargetBus::new().with(CLIENT.addr, target()))
}

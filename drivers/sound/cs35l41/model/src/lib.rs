//! Register-level CS35L41 model for SPI hosts and per-word audits.
#![forbid(unsafe_code)]
use cirrus_dsp::Register;
use cirrus_dsp_model::{Memory, Registers, Target};
use cs35l41::{
    Boost, Clock, Format, Level, Reference, Sharing, Source, Stream, Tx, irq,
    regs::{
        AMP_DIG_VOL_CTRL, AMP_OUT_MUTE, BSTCVRT_COEFF, DEVID, DSP_MBOX_2, DSP_VIRT1_MBOX_1,
        DSP_VIRT2_MBOX_3, DSP1_CCM_CORE_CTRL, IRQ1_MASK1, IRQ1_RAW_STATUS3, IRQ1_STATUS1,
        IRQ1_STATUS2, IRQ1_STATUS3, IRQ1_STATUS4, IRQ2_STATUS2, OTP_MEM0, OTPID, PLL_CLK_CTRL,
        PWR_CTRL1, PWR_CTRL2, PWR_CTRL3, REVID, SP_FORMAT, SP_FRAME_RX_SLOT, TEST_54, TEST_2084,
        TEST_3014, TEST_3854, TEST_4310, TEST_KEY_CTL,
    },
};
use spi::{Client, Mode};

/// Synthetic SPI client.
pub const CLIENT: Client = Client {
    cs: 0,
    max_hz: 12_000_000,
    mode: Mode::Mode0,
};
/// Synthetic converter components.
pub const BOOST: Boost = Boost {
    inductor_nh: 1500,
    capacitor_uf: 68,
    peak_ma: 3250,
    voltage_mv: Some(8050),
    sharing: Sharing::Independent,
};
/// Stereo with both current and voltage monitoring.
pub const STREAM: Stream = Stream {
    rate_hz: 48_000,
    width: 32,
    word: 24,
    slots: 2,
    rx: [1, 0],
    tx: [
        Some(Tx {
            slot: 0,
            source: Source::Voltage,
        }),
        Some(Tx {
            slot: 1,
            source: Source::Current,
        }),
        None,
        None,
    ],
    protocol: Format::I2s,
    master: false,
    invert_bit: false,
    invert_frame: false,
    reference: Clock {
        source: Reference::Serial,
        hz: 3_072_000,
    },
};
/// Synthetic playback level.
pub const LEVEL: Level = Level {
    volume: Some(-96),
    gain: 5,
};
/// Identification registers and OTP timing.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Device ID.
    pub id: u32,
    /// Revision.
    pub revision: u32,
    /// OTP layout ID.
    pub otp: u32,
    /// Number of unsuccessful OTP status polls before boot completes.
    pub polls: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: 0x0003_5a40,
            revision: 0xb2,
            otp: 2,
            polls: 1,
        }
    }
}
/// Fault and IRQ stimuli.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// OTP never finishes.
    BootHang,
    /// OTP reports a boot fault.
    Otp,
    /// Refuse to lock the PLL.
    Clock,
    /// Suppress PDN_DONE.
    PowerDown,
    /// Ignore CSPL commands.
    Mailbox,
    /// Ignore this many wake commands.
    Wake(u16),
    /// Raise a firmware event.
    Event(u32),
    /// Latch a group-one protection interrupt.
    Protection(u32),
    /// Drop one write to a register.
    Drop(Register),
}
#[derive(Clone, Copy)]
struct Completion {
    trigger: Register,
    word: Register,
    polls: u16,
    remaining: Option<u16>,
    result: u32,
}
/// Register effects, with independently writable DSP RAM.
pub struct Amplifier {
    cfg: ModelConfig,
    /// Register image and ordered write history.
    pub mem: Memory,
    /// Number of protected writes attempted with the key closed.
    pub violations: usize,
    polls: u8,
    key: u32,
    unlocked: bool,
    boot_hang: bool,
    pll_hang: bool,
    pdn_hang: bool,
    mailbox_hang: bool,
    wake_misses: u16,
    completions: Vec<Completion>,
}
impl Default for Amplifier {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Amplifier {
    /// Boot an amplifier with deterministic synthetic OTP contents.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut mem = Memory::default();
        mem.set(DEVID, cfg.id);
        mem.set(REVID, cfg.revision);
        mem.set(OTPID, cfg.otp);
        for i in 0..32 {
            mem.set(OTP_MEM0.at(i, 4), 0x99e8_ac17u32.rotate_left(i as u32));
        }
        mem.set(PWR_CTRL3, 0x0100_0010);
        for i in 0..4 {
            mem.set(IRQ1_MASK1.at(i, 4), u32::MAX);
        }
        Self {
            cfg,
            mem,
            violations: 0,
            polls: cfg.polls,
            key: 0,
            unlocked: false,
            boot_hang: false,
            pll_hang: false,
            pdn_hang: false,
            mailbox_hang: false,
            wake_misses: 0,
            completions: Vec::new(),
        }
    }
    /// Initial chip configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Read a register without side effects.
    pub fn reg(&self, reg: Register) -> u32 {
        self.mem.get(reg)
    }
    /// Protected test key is open.
    pub const fn unlocked(&self) -> bool {
        self.unlocked
    }
    /// Global power and amplifier enable, without the mute bit.
    pub fn audible(&self) -> bool {
        self.reg(PWR_CTRL1) & self.reg(PWR_CTRL2) & 1 != 0 && self.reg(AMP_OUT_MUTE) & 16 == 0
    }
    /// Bind an acknowledged control in a synthetic WMFW image. The
    /// DSP clears a submitted value after the requested busy reads.
    pub fn acknowledge(&mut self, reg: Register, polls: u16) {
        self.completions.push(Completion {
            trigger: reg,
            word: reg,
            polls,
            remaining: None,
            result: 0,
        });
    }
    /// Bind synthetic CSPL command and state words. Command 8 produces
    /// REINITING until `polls` busy reads, then RUNNING or ERROR.
    pub fn fast_switch(&mut self, command: Register, status: Register, polls: u16, error: bool) {
        self.completions.push(Completion {
            trigger: command,
            word: status,
            polls,
            remaining: None,
            result: u32::from(error),
        });
    }
    /// Trigger an event.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::BootHang => self.boot_hang = true,
            Fault::Otp => self.mem.set(IRQ1_STATUS3, 1 << 31),
            Fault::Clock => self.pll_hang = true,
            Fault::PowerDown => self.pdn_hang = true,
            Fault::Mailbox => self.mailbox_hang = true,
            Fault::Wake(misses) => self.wake_misses = misses,
            Fault::Protection(bits) => self.mem.set(IRQ1_STATUS1, self.reg(IRQ1_STATUS1) | bits),
            Fault::Event(msg) => {
                self.mem.set(DSP_VIRT2_MBOX_3, msg);
                self.mem
                    .set(IRQ1_STATUS2, self.reg(IRQ1_STATUS2) | irq::MBOX_WR);
            }
            Fault::Drop(reg) => self.mem.inject(cirrus_dsp_model::Fault::Drop(reg)),
        }
    }
    fn command(&mut self, cmd: u32) {
        if self.mailbox_hang || self.reg(DSP1_CCM_CORE_CTRL) & 1 == 0 {
            return;
        }
        let state = self.reg(DSP_MBOX_2);
        let next = match (cmd, state) {
            (2, 0 | 1) | (3, 2) => 0,
            (4, 0 | 1) => 2,
            (5, 1) => {
                // Simulate loss of selected non-retained registers.
                for reg in [
                    SP_FORMAT,
                    SP_FRAME_RX_SLOT,
                    cs35l41::regs::SP_RATE_CTRL,
                    cs35l41::regs::BSTCVRT_PEAK_CUR,
                    cs35l41::regs::DSP1_RX1_SRC,
                    cs35l41::regs::DSP1_RX2_SRC,
                    AMP_DIG_VOL_CTRL,
                    BSTCVRT_COEFF,
                    PLL_CLK_CTRL,
                    Register::new(0x208c),
                ] {
                    self.mem.set(reg, 0);
                }
                3
            }
            (6, 3) if self.wake_misses > 0 => {
                self.wake_misses -= 1;
                3
            }
            (1, 0 | 1) | (6, 3 | 1) => 1,
            _ => 0xffff_fffe,
        };
        self.mem.set(DSP_MBOX_2, next);
    }
}
impl Registers for Amplifier {
    fn read(&mut self, reg: Register) -> u32 {
        if reg == IRQ1_STATUS4 && !self.boot_hang {
            if self.polls != 0 {
                self.polls -= 1;
            } else {
                self.mem.set(reg, 2);
            }
        }
        for c in &mut self.completions {
            if c.word == reg
                && let Some(n) = c.remaining
            {
                if n == 0 {
                    self.mem.set(reg, c.result);
                    c.remaining = None;
                } else {
                    c.remaining = Some(n - 1);
                }
            }
        }
        self.mem.read(reg)
    }
    fn write(&mut self, reg: Register, value: u32) {
        let old = self.reg(reg);
        if !self.mem.commit(reg, value) {
            return;
        }
        if self.reg(DSP1_CCM_CORE_CTRL) & 1 != 0 {
            for c in &mut self.completions {
                if c.trigger == reg && value != 0 {
                    if c.trigger != c.word {
                        if value != 8 {
                            continue;
                        }
                        self.mem.set(c.word, 3);
                    }
                    c.remaining = Some(c.polls);
                }
            }
        }
        if reg == TEST_KEY_CTL {
            match (self.key, value) {
                (0x55, 0xaa) | (0x5555, 0xaaaa) => self.unlocked = true,
                (0xcc, 0x33) | (0xcccc, 0x3333) => self.unlocked = false,
                _ => {}
            }
            self.key = value;
        } else if [TEST_2084, TEST_54, TEST_3014, TEST_3854, TEST_4310].contains(&reg)
            && !self.unlocked
        {
            self.violations += 1;
            self.mem.set(reg, old);
        } else if [
            IRQ1_STATUS1,
            IRQ1_STATUS2,
            IRQ1_STATUS3,
            IRQ1_STATUS4,
            IRQ2_STATUS2,
        ]
        .contains(&reg)
        {
            self.mem.set(reg, old & !value);
        } else if reg == PWR_CTRL1 && old & 1 != 0 && value & 1 == 0 && !self.pdn_hang {
            self.mem
                .set(IRQ1_STATUS1, self.reg(IRQ1_STATUS1) | irq::PDN_DONE);
        } else if reg == PLL_CLK_CTRL && value & 0x810 == 0x10 && !self.pll_hang {
            self.mem.set(IRQ1_RAW_STATUS3, 2);
            self.mem.set(IRQ1_STATUS3, self.reg(IRQ1_STATUS3) | 2);
        } else if reg == DSP1_CCM_CORE_CTRL && value & 1 != 0 {
            self.mem.set(DSP_MBOX_2, 0);
        } else if reg == DSP_VIRT1_MBOX_1 {
            self.command(value);
        }
    }
    fn irq_asserted(&self) -> bool {
        (0..4).any(|i| self.reg(IRQ1_STATUS1.at(i, 4)) & !self.reg(IRQ1_MASK1.at(i, 4)) != 0)
    }
}
/// A serial bus endpoint. Use `vanish` to isolate a disconnected part.
pub fn target() -> Target<Amplifier> {
    Target::new(Amplifier::default())
}

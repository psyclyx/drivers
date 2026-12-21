//! Renesas RA9530 I²C target with timed command completion, role-dependent
//! interrupts, calibration data, packet buffers and power negotiation.
#![forbid(unsafe_code)]
use hw::{Instant, time::ms};
use i2c_model::{Target, TargetBus};
use ra9530::{
    Capacitors, Config, Mode, Receiver, Retries, Timeouts, Transmitter,
    regs::{
        CC_ERROR, CC_READ_SIZE, CC_RECEIVED, CC_SENT, CC_WRITE_SIZE, CHARGE_STAT, CHIP, CHIP_ID,
        CHIP_REVISION, CMD_TXMODE_EXIT, COM, COM_CCACTIVATE, COM_CLEAR_INT, COM_PACKET_TYPE,
        COM_RENEGOTIATE, COM_SEND_CSP, COM_SEND_EOP, COM_SEND_PP, DIE_TEMP, EPP_CAL_STATE,
        EPP_CUR_NEGOTIATED_POWER, EPP_RENEGOTIATION, EPP_REQ_MAXIMUM_POWER,
        EPP_REQ_NEGOTIATED_POWER, EPP_TX_GUARANTEED_POWER, EPP_TX_MFG_CODE, EPP_TX_POTENTIAL_POWER,
        EPT, FOD, ILIM, INT, INT_CLEAR, INT_ENABLE, IOUT, OP_DUTY, OP_FREQ, OTP_FW_MAJOR_REV,
        OTP_FW_MINOR_REV, PLIM, PP_RECEIVED, PP_SEND, PP_SENT, PROP_CURR_PWR, PROP_MODE_EN_CMD,
        PROP_MODE_ERR_STS, PROP_MODE_PWR_STEP, PROP_MODE_STAT, PROP_REQ_PWR, PROP_REQ_PWR_CMD,
        PROP_TX_POTEN_PWR, RX_CONNECTED, RX_CUR_PWR, STATUS, SYSTEM_MODE, TX_CMD, TX_CUR_PWR,
        TX_PINGFREQ, VOUT, VOUT_ON, VOUT_SET, VRECT, WPC_SPEC_REV,
    },
    wire,
};
/// Synthetic board limits.
pub const CONFIG: Config = Config {
    addr: i2c::Addr::new(0x37),
    max_output_mv: 20_000,
    max_input_ma: 2500,
    max_power_mw: 32_000,
    timeouts: Timeouts::LINUX,
    retries: Retries::LINUX,
};
/// Fixture with test-only coefficient bytes.
pub const RECEIVER: Receiver<'static> = Receiver {
    profile: Mode::Extended,
    output_mv: 9000,
    current_ma: 1000,
    capacitors: Capacitors::OneTwo,
    q: Some(8),
    resonance: Some(5),
    fod: &[0x55, 0xaa, 2, 4, 6, 8, 10, 12],
};
/// Transmit test profile.
pub const TRANSMITTER: Transmitter = Transmitter {
    initial_ma: 800,
    current_ma: 1100,
    ocp_ma: 1400,
    foreign_object_mw: 1600,
    full_min_khz: 120,
    half_min_khz: 105,
    ping_khz: 120,
};
/// Test stimuli.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Product ID.
    pub id: u16,
    /// OTP minor version.
    pub fw: u16,
    /// Initial SYSTEM_MODE.
    pub mode: u8,
    /// Command never completes.
    pub stuck: bool,
    /// Suppress TX mode entry.
    pub stuck_tx: bool,
    /// Reject renegotiation.
    pub reject_power: bool,
    /// Suppress transmission completions.
    pub skip_message: bool,
    /// Number of dropped coefficient writes.
    pub bad_fod: u8,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: CHIP,
            fw: 0x22,
            mode: 2,
            stuck: false,
            stuck_tx: false,
            reject_power: false,
            skip_message: false,
            bad_fod: 0,
        }
    }
}
/// Wireless power device.
pub struct Radio {
    /// Register RAM for external stimuli.
    pub reg: [u8; 0xc00],
    /// Configuration and fault injection.
    pub cfg: ModelConfig,
    /// Ordered byte writes with decoded addresses.
    pub writes: Vec<(u16, u8)>,
    /// Channel messages and proprietary packets sent to the peer.
    pub sent: Vec<Vec<u8>>,
    /// A single write to reject.
    pub reject: Option<u16>,
    /// Received end-of-transfer reasons.
    pub ept: Vec<u8>,
    /// Peer drops its field after a normal termination request.
    pub terminate: bool,
    index: u16,
    sub: u8,
    now: Instant,
    done: Option<Instant>,
    ignore_fod: bool,
}
impl Radio {
    /// Initialize the device with an EPP-capable peer.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut r = Self {
            reg: [0; 0xc00],
            cfg,
            writes: Vec::new(),
            sent: Vec::new(),
            reject: None,
            ept: Vec::new(),
            terminate: false,
            index: 0,
            sub: 0,
            now: Instant::ZERO,
            done: None,
            ignore_fod: false,
        };
        for (reg, val) in [
            (CHIP_ID, cfg.id),
            (CHIP_REVISION, 1),
            (OTP_FW_MAJOR_REV, 3),
            (OTP_FW_MINOR_REV, cfg.fw),
            (EPP_TX_MFG_CODE, 0x1234),
            (VOUT_SET, 900),
            (VOUT, 9000),
            (VRECT, 9500),
            (IOUT, 980),
            (DIE_TEMP, 33),
            (OP_FREQ, 109),
            (ILIM, 1500),
            (TX_CUR_PWR, 10_000),
            (RX_CUR_PWR, 8820),
            (TX_PINGFREQ, 120),
        ] {
            r.set(reg, val);
        }
        for (reg, val) in [
            (SYSTEM_MODE, cfg.mode),
            (EPP_CAL_STATE, if cfg.fw < 0x22 { 0 } else { 32 }),
            (EPP_TX_GUARANTEED_POWER, 30),
            (EPP_TX_POTENTIAL_POWER, 32),
            (EPP_CUR_NEGOTIATED_POWER, 20),
            (PROP_TX_POTEN_PWR, 60),
            (PROP_CURR_PWR, 20),
            (WPC_SPEC_REV, 0x13),
            (OP_DUTY, 204),
        ] {
            r.reg[reg as usize] = val;
        }
        r.reg[8..20].copy_from_slice(b"Jan 01 2000\0");
        r.reg[20..28].copy_from_slice(b"09:45:00");
        r.reg[32..44].copy_from_slice(b"Jan 02 2000\0");
        r.reg[44..52].copy_from_slice(b"11:22:33");
        if matches!(cfg.mode, 1..=3) {
            r.set(STATUS, VOUT_ON);
        }
        r
    }
    /// Attach as a target at the fixture address.
    pub fn bus(self) -> TargetBus {
        TargetBus::new().with(CONFIG.addr, self)
    }
    /// Word at the given address.
    pub fn word(&self, reg: u16) -> u16 {
        let i = usize::from(reg);
        u16::from_le_bytes([self.reg[i], self.reg[i + 1]])
    }
    /// Set a word directly.
    pub fn set(&mut self, reg: u16, val: u16) {
        let i = usize::from(reg);
        self.reg[i..i + 2].copy_from_slice(&val.to_le_bytes());
    }
    /// Assert interrupts until acknowledged.
    pub fn raise(&mut self, bits: u16) {
        self.set(INT, self.word(INT) | bits);
    }
    /// Fill the receive window or supply an oversize length for testing.
    pub fn message(&mut self, data: &[u8]) {
        self.set(CC_READ_SIZE, data.len() as u16);
        let n = data.len().min(1024);
        self.reg[0x800..0x800 + n].copy_from_slice(&data[..n]);
        self.raise(CC_RECEIVED);
    }
    /// Insert a proprietary packet.
    pub fn packet(&mut self, data: &[u8]) {
        let n = data.len().min(16);
        self.reg[0x58..0x58 + n].copy_from_slice(&data[..n]);
        self.raise(PP_RECEIVED);
    }
    fn channel(&mut self) {
        let n = usize::from(self.word(CC_WRITE_SIZE));
        let [hi, lo] = [self.reg[0x3f0], self.reg[0x3f1]];
        if n == 0 && hi == 0xa8 {
            self.raise(CC_SENT);
            return;
        }
        if n == 0
            || n > 1024
            || !matches!(hi >> 3, 2 | 0x13)
            || n != usize::from(u16::from_be_bytes([hi & 7, lo]))
        {
            self.raise(CC_ERROR);
            return;
        }
        self.sent.push(self.reg[0x400..0x400 + n].to_vec());
        if !self.cfg.skip_message {
            self.raise(CC_SENT);
        }
    }
    fn complete(&mut self) {
        let cmd = self.word(COM);
        self.set(COM, 0);
        match cmd {
            COM_CLEAR_INT => self.set(INT, self.word(INT) & !self.word(INT_CLEAR)),
            COM_RENEGOTIATE => {
                let target = self.reg[EPP_REQ_NEGOTIATED_POWER as usize];
                if self.cfg.reject_power
                    || target != self.reg[EPP_REQ_MAXIMUM_POWER as usize]
                    || target > self.reg[EPP_TX_GUARANTEED_POWER as usize]
                {
                    self.reg[EPP_RENEGOTIATION as usize] = 4;
                } else {
                    self.reg[EPP_CUR_NEGOTIATED_POWER as usize] = target;
                    self.reg[EPP_RENEGOTIATION as usize] = 2;
                }
            }
            PROP_MODE_EN_CMD => {
                self.reg[SYSTEM_MODE as usize] = 3;
                self.raise(PROP_MODE_STAT);
            }
            CMD_TXMODE_EXIT if matches!(self.reg[SYSTEM_MODE as usize], 8 | 9) => {
                self.reg[SYSTEM_MODE as usize] = 0;
                self.set(STATUS, 0);
            }
            PROP_REQ_PWR_CMD => {
                if self.cfg.reject_power || self.reg[PROP_MODE_PWR_STEP as usize] != 6 {
                    self.reg[PROP_MODE_ERR_STS as usize] = 1;
                } else {
                    self.reg[PROP_CURR_PWR as usize] = self.reg[PROP_REQ_PWR as usize];
                }
                self.raise(PROP_MODE_STAT);
            }
            COM_CCACTIVATE => self.channel(),
            COM_SEND_PP if self.reg[COM_PACKET_TYPE as usize] == 128 => {
                let n = wire::message_len(self.reg[PP_SEND as usize]) + 1;
                if n > 6 {
                    self.raise(CC_ERROR);
                } else {
                    self.sent.push(self.reg[0x50..0x50 + n].to_vec());
                    self.raise(PP_SENT);
                }
            }
            COM_SEND_EOP => {
                let reason = self.reg[EPT as usize];
                self.ept.push(reason);
                if reason == 0xf3 {
                    self.reg[SYSTEM_MODE as usize] = 1;
                } else if self.terminate {
                    self.reg[SYSTEM_MODE as usize] = 0;
                    self.set(STATUS, 0);
                }
            }
            COM_SEND_CSP => self.sent.push(vec![self.reg[CHARGE_STAT as usize]]),
            _ => self.raise(CC_ERROR),
        }
    }
}
impl Target for Radio {
    fn start(&mut self, read: bool) -> bool {
        self.sub = if read { 0 } else { 2 };
        self.ignore_fod = false;
        true
    }
    fn write(&mut self, v: u8) -> bool {
        if self.sub > 0 {
            self.index = (self.index << 8) | u16::from(v);
            self.sub -= 1;
            if self.sub == 0 {
                return usize::from(self.index) < self.reg.len();
            }
            return true;
        }
        let addr = self.index;
        if self.reject == Some(addr) {
            self.reject = None;
            return false;
        }
        if usize::from(addr) >= self.reg.len() {
            return false;
        }
        if addr == FOD && self.cfg.bad_fod != 0 {
            self.ignore_fod = true;
            self.cfg.bad_fod -= 1;
        }
        self.writes.push((addr, v));
        self.index += 1;
        if self.ignore_fod {
            return true;
        }
        self.reg[usize::from(addr)] = v;
        if addr == COM + 1 && !self.cfg.stuck {
            self.done = Some(self.now + ms(1));
        }
        if addr == TX_CMD && v == 128 && self.word(PLIM) != 0 && !self.cfg.stuck_tx {
            self.reg[SYSTEM_MODE as usize] = 8;
            self.set(STATUS, RX_CONNECTED);
            self.raise(RX_CONNECTED);
        }
        if addr == VOUT_SET + 1 {
            self.set(VOUT, self.word(VOUT_SET).saturating_mul(10));
        }
        true
    }
    fn read(&mut self) -> u8 {
        let b = self
            .reg
            .get(usize::from(self.index))
            .copied()
            .unwrap_or(255);
        self.index = self.index.wrapping_add(1);
        b
    }
    fn stop(&mut self) {
        self.sub = 0;
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        if self.done.is_some_and(|at| at <= now) {
            self.done = None;
            self.complete();
        }
        self.done
    }
    fn irq_asserted(&self) -> bool {
        self.word(INT) & self.word(INT_ENABLE) != 0
    }
}

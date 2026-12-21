//! WCD937x analog model behind a shared SoundWire peripheral.
//!
//! Detector inputs are raw ADC and ramp readings. The model does
//! not assume the driver's output conversion or compensation.
#![forbid(unsafe_code)]
use gpio::{Gpio, Line};
use hw::{Kind, Reg};
use soundwire::{Id, Number};
use soundwire_model::{Peripheral, Target};
use std::collections::VecDeque;
use wcd937x::{Events, Mux, Variant, regs as r};
const START: usize = 0x3000;
const SIZE: usize = 0x500;
/// Simulated nonvolatile silicon state.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Raw identification, little-endian.
    pub chip: u32,
    /// Variant, process, trim and measurement fuses.
    pub fuses: [u8; 32],
}
impl ModelConfig {
    /// Select a die with zero-valued trims.
    pub const fn new(variant: Variant) -> Self {
        let mut fuses = [0; 32];
        fuses[0] = (variant as u8) << 1;
        Self {
            chip: 0x010a_0001,
            fuses,
        }
    }
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self::new(Variant::Wcd9375)
    }
}
/// Simulated conversion faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Ignore writes to one logical analog register.
    Drop(usize),
    /// ADC stays idle.
    AdcStuck,
    /// The detector reports a hardware timeout.
    AdcTimeout,
    /// ZDET never produces a result.
    RampStuck,
    /// ZDET comparator remains charged.
    DrainStuck,
}
/// Analog register device. Attach to the codec's transmit peripheral.
pub struct Model {
    /// Chip and fuse values sampled on reset.
    pub cfg: ModelConfig,
    /// Optional conversion fault.
    pub fault: Option<Fault>,
    /// Voltage samples indexed by the MUX field.
    pub adc: [u8; 6],
    /// Optional distinct IN2 response when MICB2 is at 2.7 V.
    pub boosted: Option<u8>,
    /// One raw code per ramp, including follow-up and shunt tests.
    pub ramps: VecDeque<u16>,
    /// Raise these events on the next W1C operation.
    pub after_clear: Events,
    /// Record writes, including values written back unchanged.
    pub writes: Vec<(u32, u8)>,
    /// Number of resets observed after construction.
    pub resets: usize,
    regs: [u8; SIZE],
}
impl Model {
    /// Set a persistent analog or bus fault, or clear it.
    pub fn inject(&mut self, fault: Option<Fault>) {
        self.fault = fault;
    }
    /// Construct in the reset state with a dry, empty jack.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut model = Self {
            cfg,
            fault: None,
            adc: [0; 6],
            boosted: None,
            ramps: VecDeque::new(),
            after_clear: Events::NONE,
            writes: Vec::new(),
            resets: 0,
            regs: [0; SIZE],
        };
        model.defaults();
        model
    }
    /// Bind to an enumerated SoundWire device.
    pub fn peripheral(self, n: Number, id: Id) -> Peripheral<Self> {
        Peripheral::new(n, id, self)
    }
    /// Inspect a byte without consuming an interrupt.
    pub fn value(&self, reg: Reg<u8>) -> u8 {
        self.regs[reg.offset - START]
    }
    fn set(&mut self, reg: Reg<u8>, v: u8) {
        self.regs[reg.offset - START] = v;
    }
    fn defaults(&mut self) {
        self.regs.fill(0);
        for (reg, value) in [
            (r::ANA_HPH, 0x0c),
            (r::ANA_EAR_COMPANDER_CTL, 0x02),
            (r::ANA_TX_CH1, 0x20),
            (r::ANA_TX_CH3, 0x20),
            (r::ANA_MBHC_MECH, 0x39),
            (r::ANA_MBHC_ELECT, 0x08),
            (r::ANA_MICB1, 0x10),
            (r::ANA_MICB2, 0x10),
            (r::ANA_MICB3, 0x10),
            (r::BIAS_VBG_FINE_ADJ, 0x55),
            (r::LDORXTX_CONFIG, 0x10),
            (r::CLASSH_MODE_2, 0x3a),
            (r::FLYBACK_EN, 0x4e),
            (r::FLYBACK_VNEG_CTRL_1, 0x0b),
            (r::FLYBACK_VNEG_CTRL_4, 0x7f),
            (r::FLYBACK_VNEGDAC_CTRL_2, 0xf0),
            (r::RX_BIAS_HPH_LOWPOWER, 0x82),
            (r::RX_BIAS_FLYB_BUFF, 0xaa),
            (r::HPH_L_EN, 0x80),
            (r::HPH_R_EN, 0x80),
            (r::HPH_RDAC_CLK_CTL1, 0x99),
            (r::HPH_PA_CTL1, 0x46),
            (r::HPH_PA_CTL2, 0x50),
            (r::HPH_R_ATEST, 0x54),
            (r::HPH_L_TEST, 0xe0),
            (r::HPH_R_TEST, 0xe0),
            (r::HPH_OCP_CTL, 0x28),
            (r::HPH_CNP_WG_TIME, 0x14),
            (r::EAR_EAR_EN_REG, 0x22),
            (r::SLEEP_CTL, 0x16),
            (r::MBHC_NEW_CTL_1, 0x02),
            (r::MBHC_NEW_CTL_2, 0x01),
            (r::MBHC_NEW_PLUG_DETECT_CTL, 0xe9),
            (r::MBHC_NEW_ZDET_ANA_CTL, 0x0f),
            (r::HPH_NEW_INT_HPH_TIMER1, 0xfe),
            (r::HPH_NEW_INT_RDAC_GAIN_CTL, 0x40),
            (r::HPH_NEW_INT_RDAC_HD2_CTL_L, 0x81),
            (r::HPH_NEW_INT_RDAC_HD2_CTL_R, 0x81),
            (r::HPH_OCP_CTL, 0x28),
            (r::HPH_SURGE_HPHLR_SURGE_EN, 0x19),
            (r::MBHC_NEW_INT_MOISTURE_DET_POLLING_CTRL, 0x01),
            (r::DIGITAL_CDC_REQ_CTL, 0x01),
        ] {
            self.set(reg, value);
        }
        for (i, v) in self.cfg.fuses.into_iter().enumerate() {
            self.set(r::DIGITAL_EFUSE_REG_0.at(i, 1), v);
        }
        for (i, v) in self.cfg.chip.to_le_bytes().into_iter().enumerate() {
            self.set(r::DIGITAL_CHIP_ID0.at(i, 1), v);
        }
        for i in 0..3 {
            self.set(r::MICB1_TEST_CTL_1.at(i, 3), 0x1a);
            self.set(r::MICB1_TEST_CTL_2.at(i, 3), 0x18);
            self.set(r::DIGITAL_CDC_RX0_CTL.at(i, 1), 0xfc);
            self.set(r::DIGITAL_CDC_DMIC1_CTL.at(i, 1), 1);
            self.set(r::DIGITAL_INTR_MASK_0.at(i, 1), [0xff, 0xff, 0xf][i]);
        }
        for i in 0..8 {
            self.set(r::ANA_MBHC_BTN0.at(i, 1), (i as u8) << 4);
        }
        self.moisture(false);
        self.set(r::ANA_MBHC_RESULT_3, 0x10);
    }
    /// Set the moisture comparator state.
    pub fn moisture(&mut self, wet: bool) {
        let reg = r::MBHC_NEW_FSM_STATUS;
        self.set(reg, self.value(reg) & !0x20 | if wet { 0 } else { 0x20 });
    }
    /// Set switch position and raise the mechanical interrupt.
    pub fn plug(&mut self, present: bool) {
        let reg = r::ANA_MBHC_RESULT_3;
        self.set(
            reg,
            self.value(reg) & !0x10 | if present { 0 } else { 0x10 },
        );
        self.raise(Events::SWITCH);
    }
    /// Latch one button number and raise its press interrupt.
    pub fn press(&mut self, button: u8) {
        assert!(button < 8);
        let reg = r::ANA_MBHC_RESULT_3;
        self.set(reg, self.value(reg) & !7 | button);
        self.raise(Events::PRESS);
    }
    /// Latch unfiltered interrupt sources.
    pub fn raise(&mut self, events: Events) {
        for (i, byte) in events.0.to_le_bytes()[..3].iter().copied().enumerate() {
            let reg = r::DIGITAL_INTR_STATUS_0.at(i, 1);
            self.set(reg, self.value(reg) | byte);
        }
    }
    fn convert(&mut self, v: u8) {
        let mut status = self.value(r::MBHC_NEW_FSM_STATUS) & 0x3f;
        if v & 8 != 0 && self.value(r::ANA_MBHC_ELECT) & 0x80 != 0 {
            let mux = usize::from((self.value(r::MBHC_NEW_CTL_2) >> 4) & 7);
            let sample = self.adc.get(mux).copied().unwrap_or_default();
            let sample = if mux == Mux::In2 as usize && self.value(r::ANA_MICB2) & 0x3f == 34 {
                self.boosted.unwrap_or(sample)
            } else {
                sample
            };
            self.set(r::MBHC_NEW_ADC_RESULT, sample);
            status |= match self.fault {
                Some(Fault::AdcStuck) => 0,
                Some(Fault::AdcTimeout) => 0x80,
                _ => 0x40,
            };
        }
        self.set(r::MBHC_NEW_FSM_STATUS, status);
    }
    fn ramp(&mut self, v: u8) {
        let result = if v & 0x20 != 0 && v & 0xc0 != 0 {
            if self.fault == Some(Fault::RampStuck) {
                0
            } else {
                self.ramps.pop_front().unwrap_or(0x8000)
            }
        } else if self.fault == Some(Fault::DrainStuck) {
            return;
        } else {
            0
        };
        let [lo, hi] = result.to_le_bytes();
        self.set(r::ANA_MBHC_RESULT_1, lo);
        self.set(r::ANA_MBHC_RESULT_2, hi);
    }
}
impl Target for Model {
    fn read(&mut self, reg: u32) -> Result<u8, Kind> {
        let i = (reg as usize).checked_sub(START).ok_or(Kind::Invalid)?;
        self.regs.get(i).copied().ok_or(Kind::Invalid)
    }
    fn write(&mut self, reg: u32, v: u8) -> Result<(), Kind> {
        let addr = reg as usize;
        let i = addr.checked_sub(START).ok_or(Kind::Invalid)?;
        if (r::DIGITAL_CHIP_ID0.offset..r::DIGITAL_CHIP_ID0.offset + 4).contains(&addr)
            || (r::DIGITAL_EFUSE_REG_0.offset..r::DIGITAL_EFUSE_REG_0.offset + 32).contains(&addr)
        {
            return Err(Kind::Invalid);
        }
        let dst = self.regs.get_mut(i).ok_or(Kind::Invalid)?;
        self.writes.push((reg, v));
        if self.fault == Some(Fault::Drop(addr)) {
            return Ok(());
        }
        *dst = v;
        if addr == r::MBHC_NEW_CTL_1.offset {
            self.convert(v);
        } else if addr == r::ANA_MBHC_ZDET.offset {
            self.ramp(v);
        } else if (r::DIGITAL_INTR_CLEAR_0.offset..r::DIGITAL_INTR_CLEAR_0.offset + 3)
            .contains(&addr)
            && v != 0
        {
            let byte = r::DIGITAL_INTR_STATUS_0.at(addr - r::DIGITAL_INTR_CLEAR_0.offset, 1);
            self.set(byte, self.value(byte) & !v);
            self.raise(self.after_clear);
            self.after_clear = Events::NONE;
        }
        Ok(())
    }
    fn pending(&self) -> bool {
        (0..3).any(|i| {
            self.value(r::DIGITAL_INTR_STATUS_0.at(i, 1))
                & !self.value(r::DIGITAL_INTR_MASK_0.at(i, 1))
                != 0
        })
    }
    fn reset(&mut self) {
        self.resets += 1;
        self.defaults();
    }
}
/// Model the codec's active-low reset line.
pub struct Reset<'a> {
    /// Transmit device to reset.
    pub tx: &'a mut Peripheral<Model>,
    /// Force line writes to fail.
    pub blocked: bool,
    low: bool,
}
impl<'a> Reset<'a> {
    /// Active-low single-pin connection.
    pub const LINE: Line<()> = Line {
        pin: (),
        active_low: true,
    };
    /// Attach in the released state.
    pub fn new(tx: &'a mut Peripheral<Model>) -> Self {
        Self {
            tx,
            blocked: false,
            low: false,
        }
    }
}
impl Gpio for Reset<'_> {
    type Pin = ();
    type Error = Kind;
    fn get(&self, (): ()) -> Result<bool, Kind> {
        Ok(!self.low)
    }
    fn set(&mut self, (): (), high: bool) -> Result<(), Kind> {
        if self.blocked {
            return Err(Kind::Gone);
        }
        if self.low && high {
            self.tx.reset();
        }
        self.low = !high;
        Ok(())
    }
}

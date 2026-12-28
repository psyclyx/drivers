//! WCD939x register model behind a shared SoundWire peripheral.
//!
//! Reset values follow mainline `wcd939x-sdw.c`. The model checks the
//! order rules an analog engineer would hear: amplifiers need their
//! clocks, supplies and references, and converters need their clocks.
#![forbid(unsafe_code)]
use gpio::{Gpio, Line};
use hw::{Kind, Reg};
use soundwire::{Id, Number};
use soundwire_model::{Peripheral, Target};
use wcd939x::{Events, regs as r};
const START: usize = 0x3000;
const SIZE: usize = r::END - START;
/// Simulated silicon identity.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Raw identification, little-endian.
    pub chip: u32,
    /// Stepping of the first revision, in the amplifier status.
    pub status: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            chip: 0x010e_0100,
            status: 0,
        }
    }
}
/// Simulated register faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Ignore writes to one analog register.
    Drop(usize),
    /// The headset converter never completes.
    AdcStuck,
    /// The headset converter reports a timeout.
    AdcTimeout,
}
/// Analog register device. Attach to the codec's transmit peripheral.
pub struct Model {
    /// Identity sampled on reset.
    pub cfg: ModelConfig,
    /// Optional register fault.
    pub fault: Option<Fault>,
    /// Raise these events on the next write-one-to-clear operation.
    pub after_clear: Events,
    /// Record writes, including values written back unchanged.
    pub writes: Vec<(u32, u8)>,
    /// Headset converter samples by input selector.
    pub adc: [u8; 6],
    /// Number of resets observed after construction.
    pub resets: usize,
    /// Amplifiers or converters enabled without their prerequisites.
    pub hazards: usize,
    regs: [u8; SIZE],
}
impl Model {
    /// Construct in the reset state.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut model = Self {
            cfg,
            fault: None,
            after_clear: Events::NONE,
            writes: Vec::new(),
            adc: [0; 6],
            resets: 0,
            hazards: 0,
            regs: [0; SIZE],
        };
        model.defaults();
        model
    }
    /// Bind to an enumerated SoundWire device.
    pub fn peripheral(self, n: Number, id: Id) -> Peripheral<Self> {
        Peripheral::new(n, id, self)
    }
    /// Inspect a byte.
    pub fn value(&self, reg: Reg<u8>) -> u8 {
        self.regs[reg.offset - START]
    }
    /// Values written to one register, in order.
    pub fn history(&self, reg: Reg<u8>) -> Vec<u8> {
        let addr = reg.offset as u32;
        self.writes
            .iter()
            .filter_map(|&(a, v)| (a == addr).then_some(v))
            .collect()
    }
    fn set(&mut self, reg: Reg<u8>, v: u8) {
        self.regs[reg.offset - START] = v;
    }
    fn defaults(&mut self) {
        self.regs.fill(0);
        for (reg, value) in [
            (r::HPH, 0x0c),
            (r::EAR_COMPANDER_CTL, 0x02),
            (r::TX_CH1, 0x20),
            (r::TX_CH1.at(2, 1), 0x20),
            (r::MBHC_MECH, 0x39),
            (r::MBHC_ELECT, 0x08),
            (r::MICB1, 0x10),
            (r::MICB2, 0x10),
            (r::ZDET_BIAS_CTL, 0x46),
            (r::TEST_BLK_EN2, 0xfb),
            (r::CLASSH_MODE_2, 0x3a),
            (r::CLASSH_MODE_3, 0xf0),
            (r::VNEG_CTRL_1, 0x0b),
            (r::VNEG_CTRL_4, 0xdb),
            (r::VNEGDAC_CTRL_2, 0xf8),
            (r::RX_BIAS_HPH_LOWPOWER, 0x82),
            (r::RX_BIAS_FLYB_BUFF, 0xaa),
            (r::HPH_OCP_CTL, 0x28),
            (r::HPH_PA_CTL1, 0x46),
            (r::PA_CTL2, 0x50),
            (r::RDAC_CLK_CTL1, 0x80),
            (r::REFBUFF_LP_CTL, 0x8e),
            (r::SURGE_EN, 0x19),
            (r::EAR_DAC_CON, 0x80),
            (r::CTL_1, 0x02),
            (r::CTL_2, 0x05),
            (r::PLUG_DETECT_CTL, 0xe9),
            (r::TX_CH12_MUX, 0x11),
            (r::TX_CH12_MUX.at(1, 1), 0x23),
            (r::HPH_TIMER1, 0xfe),
            (r::RDAC_BIAS_LOHIFI, 0x64),
            (r::TXFE_ICTRL_STG2MAIN_ULP, 0x05),
            (r::TXFE_ICTRL_STG2CASC_ULP, 0x13),
            (r::CDC_DIG_CLK_CTL, 0xf0),
            (r::CDC_ANA_TX_CLK_CTL, 0x1e),
            (r::CDC_REQ_CTL, 0x01),
            (r::CDC_AMIC_CTL, 0x0f),
            (r::CDC_DMIC_CTL, 0x04),
            (r::CDC_DMIC_RATE_1_2, 0x11),
            (r::CDC_DMIC_RATE_1_2.at(1, 1), 0x11),
            (r::CFG0, 0x07),
        ] {
            self.set(reg, value);
        }
        for i in 0..2 {
            self.set(r::HPH_L_EN.at(i, 3), 0x80);
            self.set(r::RDAC_HD2_CTL_L.at(i, 1), 0xa0);
            for (reg, value) in [
                (r::COMP_CTL0, 0x60),
                (r::COMP_CTL7, 0x08),
                (r::COMP_CTL12, 0x1e),
                (r::COMP_CTL12.at(1, 1), 0x2a),
                (r::COMP_CTL12.at(2, 1), 0x36),
                (r::COMP_CTL12.at(3, 1), 0x3c),
            ] {
                self.set(reg.at(i, 0x20), value);
            }
        }
        for (i, (ctl1, ctl2)) in [(0x1a, 0), (0x1a, 0), (0x9a, 0x80), (0x1a, 0x80)]
            .into_iter()
            .enumerate()
        {
            self.set(r::MICB1_TEST_CTL_1.at(i, 3), ctl1);
            self.set(r::MICB1_TEST_CTL_2.at(i, 3), ctl2);
            self.set(r::CDC_DMIC1_CTL.at(i, 1), 1);
        }
        for i in 0..8 {
            self.set(r::MBHC_BTN0.at(i, 1), (i as u8) << 4);
        }
        for (i, v) in [0xff, 0xe7, 0x0e].into_iter().enumerate() {
            self.set(r::INTR_MASK_0.at(i, 1), v);
        }
        for (i, v) in self.cfg.chip.to_le_bytes().into_iter().enumerate() {
            self.set(r::CHIP_ID0.at(i, 1), v);
        }
        self.set(r::STATUS_REG_1, self.cfg.status);
    }
    /// Latch one button number and raise its press interrupt.
    pub fn press(&mut self, button: u8) {
        assert!(button < 8);
        let reg = r::MBHC_RESULT_3;
        self.set(reg, self.value(reg) & !7 | button);
        self.raise(Events::PRESS);
    }
    fn convert(&mut self, v: u8) {
        let mut status = self.value(r::FSM_STATUS) & 0x3f;
        if v & 8 != 0 && self.value(r::MBHC_ELECT) & 0x80 != 0 {
            let mux = usize::from((self.value(r::CTL_2) >> 4) & 7);
            // A contact without its supply reads nothing, and the output
            // pull-downs hide the headphone contacts.
            let powered = self.value(r::MICB2) & 0xc0 == 0x40;
            let pulled = mux > 3 && self.value(r::PA_CTL2) & 0x50 != 0;
            let sample = if powered && !pulled { self.adc[mux] } else { 0 };
            self.set(r::ADC_RESULT, sample);
            status |= match self.fault {
                Some(Fault::AdcStuck) => 0,
                Some(Fault::AdcTimeout) => 0x80,
                _ => 0x40,
            };
        }
        self.set(r::FSM_STATUS, status);
    }
    /// Latch unfiltered interrupt sources.
    pub fn raise(&mut self, events: Events) {
        for (i, byte) in events.0.to_le_bytes()[..3].iter().copied().enumerate() {
            let reg = r::INTR_STATUS_0.at(i, 1);
            self.set(reg, self.value(reg) | byte);
        }
    }
    /// Bandgap, receive bias and clocks, flyback and buck.
    fn output_ready(&self) -> bool {
        self.value(r::BIAS) & 0xc0 == 0x80
            && self.value(r::RX_SUPPLIES) & 0xc1 == 0xc1
            && self.value(r::CDC_ANA_CLK_CTL) & 7 == 7
            && self.value(r::CDC_DIG_CLK_CTL) & 7 == 7
    }
    fn check(&mut self, addr: usize, old: u8, new: u8) {
        let rising = new & !old;
        let bad = match addr {
            a if a == r::HPH.offset => {
                let pa = rising >> 6;
                pa != 0 && (!self.output_ready() || new >> 4 & pa != pa)
            }
            a if a == r::EAR.offset => {
                rising & 0x80 != 0
                    && (!self.output_ready() || self.value(r::CDC_EAR_GAIN_CTL) & 1 == 0)
            }
            a if a == r::RX_SUPPLIES.offset => {
                old & !new & 0xc0 != 0
                    && (self.value(r::HPH) & 0xc0 != 0 || self.value(r::EAR) & 0x80 != 0)
            }
            a if (r::MICB1.offset..=r::MICB4.offset).contains(&a) => {
                new & 0xc0 == 0x40 && self.value(r::BIAS) & 0x80 == 0
            }
            _ => false,
        };
        self.hazards += usize::from(bad);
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
        let id = r::CHIP_ID0.offset;
        if (id..id + 4).contains(&addr) || addr == r::STATUS_REG_1.offset {
            return Err(Kind::Invalid);
        }
        let old = *self.regs.get(i).ok_or(Kind::Invalid)?;
        self.writes.push((reg, v));
        if self.fault == Some(Fault::Drop(addr)) {
            return Ok(());
        }
        self.check(addr, old, v);
        self.regs[i] = v;
        if addr == r::CTL_1.offset {
            self.convert(v);
        }
        let clear = r::INTR_CLEAR_0.offset;
        if (clear..clear + 3).contains(&addr) && v != 0 {
            let byte = r::INTR_STATUS_0.at(addr - clear, 1);
            self.set(byte, self.value(byte) & !v);
            self.raise(self.after_clear);
            self.after_clear = Events::NONE;
        }
        Ok(())
    }
    fn pending(&self) -> bool {
        (0..3).any(|i| {
            self.value(r::INTR_STATUS_0.at(i, 1)) & !self.value(r::INTR_MASK_0.at(i, 1)) != 0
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
    /// Whether the codec is held in reset.
    pub const fn held(&self) -> bool {
        self.low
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

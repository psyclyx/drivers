//! Manual voltage control with the dedicated adapter connected to ADC5.
use core::num::NonZeroU8;
use hw::{Bound, Kind, time::ms};
use qcom_smb5::{
    qc::Settings,
    regs::{AICL_OPTIONS, ICL_MAX_STATUS, PULSE_MAX, TYPE_C_MISC, TYPE_C_SNK},
};
use qcom_smb5_model::{BANK, Output, Page, Source};
use qcom_vadc::{Generation::Adc5, channel::Voltage, scale::Divider};
use spmi::Data;
use spmi_model::{Target, TargetBus};
pub(super) const SETTINGS: Settings = Settings {
    maximum_mv: 12_000,
    transition_ma: 500,
    authentication: true,
    tolerance_uv: 125_000,
    samples: NonZeroU8::new(2).unwrap(),
    settle: ms(2),
    voltage: Bound::new(ms(10), ms(1)),
};
pub(super) const ADC: qcom_vadc::Config = qcom_vadc_model::config(Adc5, false);
pub(super) const CHANNEL: Voltage = Voltage {
    channel: qcom_vadc_model::channel(Adc5),
    divider: Divider::new(1, 10).unwrap(),
};
pub(super) struct Meter {
    pub adc: qcom_vadc_model::Page,
    pub signal: Output,
}
impl Target for Meter {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        let code = (u64::from(self.signal.vbus()) * 0x70e4 / 18_750_000) as u16;
        self.adc.input(code);
        self.adc.transfer(offset, data)
    }
}
pub(super) fn populate(b: &mut TargetBus, signal: Output, source: Source) {
    let cc = b.target::<Page>(BANK.typec).unwrap();
    cc.regs[TYPE_C_MISC as usize] = 9;
    cc.regs[TYPE_C_SNK as usize] = 2;
    let usb = b.target::<Page>(BANK.usb).unwrap();
    usb.adapter(source);
    usb.regs[AICL_OPTIONS as usize] = 0x8c;
    usb.regs[PULSE_MAX as usize] = 0x55;
    let dcdc = b.target::<Page>(BANK.dcdc).unwrap();
    dcdc.regs[ICL_MAX_STATUS as usize + 2] = 38;
    let adc = qcom_vadc_model::Page::new(
        qcom_vadc_model::ModelConfig {
            polls: 0,
            ..qcom_vadc_model::ModelConfig::default()
        },
        Adc5,
        false,
    );
    b.attach(ADC.page, Meter { adc, signal });
}

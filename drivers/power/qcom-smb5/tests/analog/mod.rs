//! ADC5, QPNP and SMB5 sharing one bus. The fixture starts unplugged.
use super::profile::{MITIGATION, PLAN};
use adc::Window;
use core::num::{NonZeroU8, NonZeroU32};
use hw::{Bound, Diag, Kind, Sleep, error::BusError, time::ms};
use qcom_smb5::{
    Controller, Error, Fault, Result,
    connector::{Cause, Discharge, Limits, Monitor, Path, Probe, Sampling, Scale, Scan, Timing},
    regs::RT_STS,
};
use qcom_smb5_model::{BANK, CONFIG, Page};
use qcom_vadc::{Generation::Adc5, channel::Voltage, scale::Divider};
use qpnp::pins::{Buffer, Mode, Pad, Pin};
use spmi::Spmi;
use spmi_model::TargetBus;
pub(super) const ADC: qcom_vadc::Config = qcom_vadc_model::config(Adc5, false);
pub(super) const PAGES: [spmi::Peripheral; 2] = [ADC.page, qpnp_model::KEY];
pub(super) const LIMITS: Limits = Limits {
    hot: 60_000,
    cool: 40_000,
    rise: None,
};
pub(super) const TABLE: &[(u32, i32)] = &[
    (1_200_000, -20_000),
    (1_000_000, 0),
    (800_000, 20_000),
    (200_000, 80_000),
];
const fn channel(id: u16) -> Voltage {
    let mut channel = qcom_vadc_model::channel(Adc5);
    channel.id = id;
    Voltage {
        channel,
        divider: if id < 0x86 {
            Divider::UNITY
        } else {
            Divider::new(1, 4).unwrap()
        },
    }
}
pub(super) fn monitor() -> Monitor<'static, Voltage> {
    let probes = [0x84, 0x85].map(|id| Probe {
        channel: channel(id),
        valid: Window::new(190_000, 1_250_000).unwrap(),
        scale: Scale::Voltage,
        curve: thermal::Curve::new(TABLE).unwrap(),
    });
    Monitor::new(probes, LIMITS, Sampling::LINUX).unwrap()
}
pub(super) const SCAN: Scan<Voltage> = Scan {
    channel: channel(0x86),
    dry_uv: NonZeroU32::new(3_000_000).unwrap(),
    samples: NonZeroU8::MIN,
    timing: Timing::LINUX,
};
pub(super) const DISCHARGE: Discharge<Voltage, ()> = Discharge {
    line: gpio::Line {
        pin: (),
        active_low: false,
    },
    vbus: channel(0x87),
    path: Path::Residual,
    maximum_uv: 5_200_000,
    safe_uv: 500_000,
    samples: NonZeroU8::MIN,
    readback: Some(ms(1)),
    fall: Bound::new(ms(5), ms(1)),
};
pub(super) fn populate(b: &mut TargetBus) {
    let mut adc = qcom_vadc_model::Page::new(
        qcom_vadc_model::ModelConfig {
            polls: 0,
            ..qcom_vadc_model::ModelConfig::default()
        },
        Adc5,
        false,
    );
    for (id, uv) in [
        (0x84, 800_000),
        (0x85, 900_000),
        (0x86, 4_500_000),
        (0x87, 100_000),
    ] {
        adc.level(id, channel(id).divider.code(uv).unwrap());
    }
    b.attach(ADC.page, adc);
    b.attach(qpnp_model::KEY, qpnp_model::Page::new(qpnp_model::KEY));
    b.target::<Page>(BANK.usb).unwrap().regs[RT_STS as usize] = 0;
}
pub(super) struct Stack {
    pub ctrl: Controller,
    pub adc: qcom_vadc::Controller,
    pub gpio: Pin,
}
fn map(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
pub(super) async fn prepare<B: Spmi, H: Sleep + Diag>(b: &mut B, h: &H) -> Result<Stack> {
    let mut gpio = Pin::probe(b, h, qpnp_model::BANK, 2).await.map_err(map)?;
    gpio.configure(
        b,
        h,
        Mode::Bidirectional(false),
        Pad {
            source: 0,
            bias: gpio::Bias::None,
            buffer: Buffer::PushPull,
            strength: 1,
        },
    )
    .await
    .map_err(map)?;
    let mut adc = qcom_vadc::Controller::new(ADC);
    adc.start(b, h).await.map_err(map)?;
    let mut ctrl = Controller::new(CONFIG);
    ctrl.start(b, h).await?;
    ctrl.thermal(b, h, MITIGATION, Some(PLAN.trips)).await?;
    ctrl.regulate(b, h, PLAN).await?;
    Ok(Stack { ctrl, adc, gpio })
}
impl Stack {
    pub(super) async fn exercise<B: Spmi, H: Sleep + Diag>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let mut probe = monitor();
        self.ctrl
            .monitor(b, h, &mut self.adc, &mut probe, 25000)
            .await?;
        self.ctrl.protect(b, h, Cause::Water).await?;
        self.ctrl.moisture(b, h, &mut self.adc, SCAN).await?;
        let mut output = self
            .ctrl
            .discharge(b, &mut self.adc, &mut self.gpio, DISCHARGE);
        output.start(h).await?;
        output.stop(h).await?;
        self.ctrl
            .recover_connector(b, h, &mut self.adc, &mut probe)
            .await
    }
}

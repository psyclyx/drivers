//! A licensed primary share, QG gauge and CE connected to a PMIC GPIO.
use bq25600::parallel::Parallel;
use charger::{
    Load, Point,
    secondary::{Feed, Grant, Role, Supply},
};
use hw::{Diag, Kind, Sleep, error::BusError};
use i2c_model::SimI2c;
use qcom_qg::{
    Batch,
    parallel::{Sensor, Wiring},
};
use qcom_smb5::{
    Controller, Error, Fault, Input, Result,
    regs::{TYPE_C_MISC, TYPE_C_SNK},
};
use qcom_smb5_model::{BANK, CONFIG, PROFILE, Page};
use qpnp::pins::{Buffer, Mode, Pad, Pin};
use spmi::Spmi;
use spmi_model::TargetBus;
pub(super) const EXTRAS: [spmi::Peripheral; 2] = [qpnp_model::KEY, qcom_qg_model::PAGE];
pub(super) const FEED: Feed = Feed {
    supply: Supply::Usb,
    point: Point {
        uv: 5_000_000,
        ua: 2_000_000,
    },
};
pub(super) const TOTAL: Load = Load {
    input_ua: 1_750_000,
    charge_ua: 1_900_000,
    float_uv: 4_200_000,
};
pub(super) const PRIMARY: u16 = 750;
pub(super) const WIRING: Wiring = Wiring {
    external_shunt: false,
    pump_iin: true,
};
pub(super) fn populate(b: &mut TargetBus) {
    b.attach(EXTRAS[0], qpnp_model::Page::new(EXTRAS[0]));
    b.attach(
        EXTRAS[1],
        qcom_qg_model::Gauge::new(qcom_qg_model::ModelConfig::default()),
    );
    let cc = &mut b.target::<Page>(BANK.typec).unwrap().regs;
    cc[TYPE_C_MISC as usize] = 9;
    cc[TYPE_C_SNK as usize] = 2;
}
pub(super) struct Stack {
    pub main: Controller,
    pub chip: bq25600::Controller,
    pub pin: Pin,
    pub fg: qcom_qg::Controller,
    pub grant: Grant,
}
fn map(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        k => Fault::Bus(k).into(),
    }
}
pub(super) async fn prepare<B: Spmi, H: Sleep + Diag>(
    b: &mut B,
    h: &H,
    variant: bq25600::Variant,
) -> Result<(Stack, SimI2c)> {
    let mut pin = Pin::probe(b, h, qpnp_model::BANK, 2).await.map_err(map)?;
    pin.configure(
        b,
        h,
        Mode::Bidirectional(true),
        Pad {
            source: 0,
            bias: gpio::Bias::None,
            buffer: Buffer::PushPull,
            strength: 1,
        },
    )
    .await
    .map_err(map)?;
    let mut fg = qcom_qg::Controller::new(qcom_qg_model::CONFIG);
    fg.start(b, h).await.map_err(map)?;
    let mut main = Controller::new(CONFIG);
    main.start(b, h).await?;
    main.configure(
        b,
        h,
        qcom_smb5::Charge {
            current_ma: 1000,
            ..PROFILE
        },
    )
    .await?;
    main.usb(b, h, Input::Current(PRIMARY)).await?;
    main.enable(b, h, true).await?;
    let grant = main.allocation(Role::Parallel, FEED, TOTAL, PRIMARY)?;
    let mut chip = bq25600::Controller::with_variant(bq25600_model::CONFIG, variant).unwrap();
    let id = match variant {
        bq25600::Variant::Bq25600 => 0,
        bq25600::Variant::Bq25601D => 2 << 3,
    };
    let bus = i2c_model::TargetBus::new().with(
        bq25600_model::CONFIG.addr,
        bq25600_model::Charger::new(bq25600_model::ModelConfig { id, otg: false }),
    );
    let mut dev = SimI2c::new(bus);
    chip.start(&mut dev, h).await.map_err(map)?;
    chip.stop(&mut dev, h).await.map_err(map)?;
    dev.bus
        .target_mut::<bq25600_model::Charger>(bq25600_model::CONFIG.addr)
        .unwrap()
        .writes
        .clear();
    Ok((
        Stack {
            main,
            chip,
            pin,
            fg,
            grant,
        },
        dev,
    ))
}
pub(super) fn branch<'a>(
    c: &'a mut bq25600::Controller,
    pin: &'a mut Pin,
) -> Parallel<'a, (), Pin> {
    Parallel {
        controller: c,
        maximum: bq25600_model::CONFIG.profile,
        pins: pin,
        ce: gpio::Line {
            pin: (),
            active_low: true,
        },
        readback: Some(core::time::Duration::ZERO),
    }
}
pub(super) fn sense(c: &mut qcom_qg::Controller) -> Sensor<'_, impl FnMut(Batch)> {
    Sensor {
        controller: c,
        wiring: WIRING,
        consume: |_: Batch| {},
    }
}

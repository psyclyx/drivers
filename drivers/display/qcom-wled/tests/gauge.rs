//! Two flash engines drawing their own measurements from one QG.
use proptest::prelude::*;
use qcom_flash::{Controller as Camera, Input};
use qcom_flash_model as camera;
use qcom_qg::{Controller as Gauge, Storage};
use qcom_qg_model as gauge;
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, map, windows};
use qcom_wled::{Battery, Controller, Invalid, Light};
use qcom_wled_model as wled;
use sim::{DMA_BASE, Sim};

fn world() -> Sim<ArbModel> {
    let mut arb = ArbModel::new(ModelConfig::default());
    let pages = wled::PAGES
        .into_iter()
        .chain(gauge::PAGES)
        .chain(camera::PAGES);
    for (i, page) in pages.enumerate() {
        arb.assign(i as u16, page, 0, true);
    }
    let mut meter = gauge::Gauge::new(gauge::ModelConfig::default());
    meter.word(0xc6, 1000);
    arb.bus = wled::bus()
        .with(gauge::PAGE, meter)
        .with(gauge::SDAM, gauge::Store::default())
        .with(camera::PAGE, camera::Model::default());
    Sim::new(arb, DMA_BASE)
}

#[test]
fn measure_before_each_pulse_and_decline_after_a_load_step() {
    let s = world();
    let regs = s.mmio();
    let mut b = Arb::new(
        windows(&regs),
        ArbConfig {
            channels: 5,
            ..ArbConfig::HOLI
        },
    );
    b.start(&s).unwrap();
    let mut gauge = Gauge::new(gauge::CONFIG);
    let mut sd = Storage::new(gauge::SDAM);
    let mut display = Controller::new(wled::CONFIG).unwrap();
    let mut camera = Camera::new(camera::CONFIG).unwrap();
    let time = gauge::RECORD.seconds;
    s.run(async {
        gauge.start(&mut b, &s).await.unwrap();
        sd.store(&mut b, &s, gauge::RECORD).await.unwrap();
        display.start(&mut b, &s).await.unwrap();
        camera.start(&mut b, &s).await.unwrap();
        let meter = gauge
            .flash_supply(&mut b, &s, &sd, time, 10)
            .await
            .unwrap()
            .unwrap();
        let supply = Battery::try_from(meter).unwrap();
        assert_eq!(
            supply,
            Battery {
                ocv_mv: 3810,
                resistance_mohm: 90,
                load_ma: 306
            }
        );
        let on = display
            .flash(&mut b, &s, Light::Flash, 80, supply)
            .await
            .unwrap();
        assert_eq!(on, 80);
        assert_eq!(display.light(), Some(Light::Flash));
        display.flash_off(&mut b, &s).await.unwrap();
        // A second reading supplies the camera's independent converter.
        let battery: qcom_flash::Battery = gauge
            .flash_supply(&mut b, &s, &sd, time + 1, 10)
            .await
            .unwrap()
            .unwrap();
        let pulse = camera
            .apply(&mut b, &s, camera::PULSE, Input::Gauge(battery))
            .await
            .unwrap();
        assert_eq!(pulse.total(), 750_000);
        camera.off(&mut b, &s, 1).await.unwrap();
        // Lower OCV, a larger resistance and a heavy load constrain both.
        sd.store(
            &mut b,
            &s,
            qcom_qg::Record {
                ocv: 3_000_000,
                resistance: 500,
                ..gauge::RECORD
            },
        )
        .await
        .unwrap();
        s.with_device(|d, _| {
            d.bus
                .target::<gauge::Gauge>(gauge::PAGE)
                .unwrap()
                .word(0xc6, 25_000);
        });
        let low = gauge
            .flash_supply(&mut b, &s, &sd, time + 2, 10)
            .await
            .unwrap()
            .unwrap();
        assert_eq!(
            display
                .flash(&mut b, &s, Light::Torch, 20, low.try_into().unwrap())
                .await,
            Err(Invalid::Level.into())
        );
        assert!(matches!(
            camera
                .apply(&mut b, &s, camera::PULSE, Input::Gauge(low))
                .await,
            Err(qcom_flash::Error::Invalid(qcom_flash::Invalid::Budget(0)))
        ));
        assert!(display.light().is_none());
        s.with_device(|d, _| {
            assert_eq!(
                d.bus
                    .target::<camera::Model>(camera::PAGE)
                    .unwrap()
                    .active(),
                0
            );
        });
        camera.stop(&mut b, &s).await.unwrap();
        display.stop(&mut b, &s).await.unwrap();
        gauge.stop(&mut b, &s).await.unwrap();
    });
    let trace = s.records();
    assert_eq!(probe::audit::fences(&trace, map()).count(), 0);
    assert_eq!(probe::audit::sync(&trace, map()).count(), 0);
}

proptest! {
    #[test]
    fn checked_units(ocv_uv in 0u32..70_000_000,resistance_uohm in 0u32..70_000_000,load_ua in -10_000_000i32..70_000_000){
        let sample=charger::Battery{ocv_uv,resistance_uohm,load_ua};
        let out=Battery::try_from(sample);
        let valid=(1000..65_536_000).contains(&ocv_uv) &&
            (1..=65_535_000).contains(&resistance_uohm) && load_ua<=65_535_000;
        prop_assert_eq!(out.is_ok(),valid);
        if let Ok(b)=out{
            prop_assert_eq!(u32::from(b.ocv_mv),ocv_uv/1000);
            prop_assert_eq!(u32::from(b.resistance_mohm),resistance_uohm.div_ceil(1000));
            prop_assert_eq!(i32::from(b.load_ma),(load_ua.max(0)+999)/1000);
        }
    }
}

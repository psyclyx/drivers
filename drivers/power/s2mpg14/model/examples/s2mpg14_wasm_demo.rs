//! Exercise a shared enable field, RTC and regulator readback.
use i2c_model::SimI2c;
use s2mpg14::{Chip, Controller, Mode, Rail, supply::Voltage};
use s2mpg14_model::{bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let chip = Chip::S2mpg14;
    let mut b = SimI2c::new(bus(chip));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Controller::new(config(chip));
    s.run(async {
        p.start(&mut b, &s).await.unwrap();
        let t = rtc::RtcTime::new(2024, 2, 29, 23, 59, 59);
        assert!(p.init_rtc(&mut b, &s, Some(t)).await.unwrap());
        let output = Rail::Ldo(11);
        let req = Voltage {
            min_uv: 825_000,
            max_uv: 850_000,
            rate: Some(6250),
        };
        let sel = p.set_voltage(&mut b, &s, output, req).await.unwrap();
        p.set_mode(&mut b, &s, output, Mode::Normal).await.unwrap();
        assert_eq!(p.voltage(&mut b, &s, output).await.unwrap(), sel);
        assert_eq!(p.time(&mut b, &s).await.unwrap(), t);
        p.stop(&mut b, &s).await.unwrap();
        println!("LDO11 {} µV at {t:?}", sel.uv);
    });
}

//! Two independent camera peripherals on the same adapter.
use camera_ctrl::{
    Actuator, Config, Width,
    actuator::Travel,
    lc898128::{Axes, Command, Controller, Entry, Mode},
};
use camera_ctrl_model::lens::{Chip, LensModel, ModelConfig};
use hw::{Bound, time::ms};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let af = Addr::new(0x30);
    let dsp = Addr::new(0x32);
    let targets = TargetBus::new()
        .with(af, LensModel::new(ModelConfig::new(Chip::Sem1215s)))
        .with(dsp, LensModel::new(ModelConfig::new(Chip::Lc898128)));
    let mut bus = SimI2c::new(targets);
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let motion = Travel {
        minimum: 100,
        maximum: 900,
        step: 50,
        park: 200,
        settle: ms(2),
    };
    let bound = Bound::new(ms(8), ms(1));
    let mut drive =
        Actuator::sem1215s(Config::new(af, Width::U16, Width::U8), motion, bound).unwrap();
    let mut ois = Controller::new(Config::new(dsp, Width::U16, Width::U32), bound).unwrap();
    sim.run(async {
        drive.start(&mut bus, &sim, motion.park).await.unwrap();
        ois.start(&mut bus, &sim, Entry::Booted).await.unwrap();
        drive.move_to(&mut bus, &sim, 340).await.unwrap();
        ois.apply(
            &mut bus,
            &sim,
            &[
                Command::Center(Axes::Both),
                Command::Mode(Mode::Still),
                Command::Enable {
                    retain: false,
                    drift: true,
                },
            ],
        )
        .await
        .unwrap();
        ois.stop(&mut bus, &sim).await.unwrap();
        drive.stop(&mut bus, &sim).await.unwrap();
    });
    let lens = bus.bus.target_mut::<LensModel>(af).unwrap();
    assert_eq!(lens.positions(), &[250, 300, 340, 290, 240, 200]);
    println!("camera lens focus ramp and park {:?}", lens.positions());
    let stabilizer = bus.bus.target_mut::<LensModel>(dsp).unwrap();
    assert_eq!(stabilizer.violations(), 0);
    assert_eq!(stabilizer.commands().last(), Some(&(0xf019, 1)));
    println!(
        "camera OIS reached standby after {} messages",
        stabilizer.commands().len()
    );
}

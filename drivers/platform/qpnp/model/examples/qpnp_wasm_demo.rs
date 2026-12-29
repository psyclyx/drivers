//! Read PM6350 key state over ideal SPMI.
use qpnp::{
    Controller, TempAlarm,
    alarm::{Config, Control, Source},
    restart::{Reason, RestartReason},
    voltage::{Row, VoltageAdjust},
};
use qpnp_model::{PON, Page, bus};
fn main() {
    let mut bus = bus();
    let sim = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut pon = Controller::new(qpnp_model::KEYS);
    sim.run(async {
        pon.start(&mut bus, &sim).await.unwrap();
        bus.target::<Page>(PON).unwrap().set(0x10, 1);
        let keys = pon.keys(&mut bus, &sim).await.unwrap();
        assert!(keys.power && !keys.resin);
        println!("PM6350 power key");
        let page = qpnp_model::THERMAL;
        let mut alarm = TempAlarm::new(Config {
            page,
            control: Control::Hardware,
            source: Source::Stages,
            critical: Some(115_000),
        });
        alarm.start(&mut bus, &sim).await.unwrap();
        assert!(bus.target::<Page>(page).unwrap().thermal_state(3));
        let sample = alarm.sample(&mut bus, &sim).await.unwrap();
        assert_eq!(sample.temperature, 117_000);
        alarm.stop(&mut bus, &sim).await.unwrap();
        println!("{sample:?}");
        let restart = RestartReason::new(qpnp_model::SDAM2);
        let record = VoltageAdjust::new(0, Row::Canoe).unwrap();
        let mut bus = qpnp_model::pmk8850();
        println!("{:?}", record.read(&mut bus, &sim).await.unwrap());
        let reason = Reason::from_command("recovery").unwrap();
        restart.write(&mut bus, &sim, reason).await.unwrap();
        println!("{:?}", restart.read(&mut bus, &sim).await.unwrap());
    });
}

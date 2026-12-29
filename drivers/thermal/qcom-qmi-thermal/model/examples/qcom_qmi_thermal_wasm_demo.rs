//! Read a remote sensor, then program and release a cooling vote.
use qcom_qmi_thermal::{Action, Command, Config, Controller, Device, Service};
use qcom_qmi_thermal_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut devices = [Device::EMPTY; 2];
    let mut rx = [0; Service::Sensor.receive()];
    for service in [Service::Sensor, Service::SensorV2, Service::Cooling] {
        let mut c = Controller::new(service, &mut rx[..], &mut devices, Config::LINUX).unwrap();
        let mut remote = Model::new(ModelConfig {
            service,
            ..ModelConfig::default()
        });
        let command = match service {
            Service::Sensor => {
                remote.sensor(b"zone", 0x4230_0000);
                Command::Read(0)
            }
            Service::SensorV2 => {
                remote.sensor(b"zone", 44_000);
                Command::Read(0)
            }
            Service::Cooling => {
                remote.cooler(b"limiter", 8);
                Command::Cool(0, Action::Set(3))
            }
        };
        s.run(c.start(&mut remote, &s)).unwrap();
        let result = s
            .run(c.execute(&mut remote, &s, command, &mut |_| {}))
            .unwrap();
        println!("{service:?} {result:?}");
        s.run(c.release(&mut remote, &s, &mut |_| {})).unwrap();
        c.stop(&s).unwrap();
    }
}

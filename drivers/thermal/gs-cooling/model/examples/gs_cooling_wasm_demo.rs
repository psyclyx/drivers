//! Limit the rate of an active CPU cluster and release the limit.
use clock::{Ceiling, OperatingPoint};
use gs_cooling::{Config, Controller, Levels};
use gs_cooling_model::Model;
use hw::{NopHal, hal::block_on};
use thermal::{Connection, Cooling};

fn main() {
    let points = [
        OperatingPoint {
            khz: 2_000_000,
            uv: 950_000,
        },
        OperatingPoint {
            khz: 900_000,
            uv: 700_000,
        },
    ];
    let mut cpu = Controller::new(Config {
        cpu: 0,
        levels: Levels::new(&points).unwrap(),
        link: None,
    });
    let mut p = Model::new(gs_cooling_model::ModelConfig::default());
    let h = NopHal;
    cpu.start(&h).unwrap();
    block_on(
        async {
            let mut c = Connection {
                provider: &mut p,
                bus: &mut (),
            };
            cpu.cool(&mut c, &h, 1).await.unwrap();
            assert_eq!(c.provider.caps()[0], Ceiling::Rate(900_000_000));
            println!("CPU limit {:?}", c.provider.caps()[0]);
            cpu.stop(&mut c, &h).await.unwrap();
            assert_eq!(c.provider.caps()[0], Ceiling::Unbounded);
        },
        || panic!("unexpected yield"),
    );
}

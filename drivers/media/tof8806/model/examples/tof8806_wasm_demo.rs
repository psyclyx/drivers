//! Start the simulated sensor, take three distances and go to standby.
use hw::{Bound, time::ms};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
use tof8806::{Config, Controller};
use tof8806_model::{ModelConfig, TofModel};

fn main() {
    let address = Addr::new(0x41);
    let target = TofModel::new(ModelConfig::default());
    let mut bus = SimI2c::new(TargetBus::new().with(address, target));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(Config::new(address)).unwrap();
    s.run(async {
        let info = c.start(&mut bus, &s).await.unwrap();
        assert_eq!(info.serial, 0x1234_5678);
        c.measure(&mut bus, &s).await.unwrap();
        for _ in 0..3 {
            let f = c
                .wait_frame(&mut bus, &s, Bound::new(ms(200), ms(5)))
                .await
                .unwrap();
            // Polling every 5 ms blurs the host side of the clock ratio.
            assert!(f.distance_mm.abs_diff(640) < 60);
        }
        c.stop(&mut bus, &s).await.unwrap();
    });
    println!("tof8806 simulated ranging returned to standby");
}

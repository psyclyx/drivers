//! Simulated, independently set currents and hardware flash timeout.
use hw::{Bound, time::ms};
use i2c::Addr;
use i2c_model::{SimI2c, TargetBus};
use lm3644::{Budget, Config, Controller, Flags, Limits, Request, Strobe};
use lm3644_model::{FlashModel, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};

const LIMITS: Limits = Limits {
    flash: Budget {
        channel_ua: [650_000, 450_000],
        total_ua: 820_000,
    },
    torch: Budget {
        channel_ua: [100_000, 120_000],
        total_ua: 165_000,
    },
    timeout_ms: 400,
};

fn main() {
    let address = Addr::new(0x62);
    let target = FlashModel::new(ModelConfig::default());
    let mut bus = SimI2c::new(TargetBus::new().with(address, target));
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(Config::new(address, LIMITS)).unwrap();
    s.run(async {
        c.start(&mut bus, &s).await.unwrap();
        let pulse = Request::Flash {
            ua: [100_000, 150_000],
            timeout_ms: 10,
            strobe: Strobe::Software,
        };
        c.apply(&mut bus, &s, pulse).await.unwrap();
        let report = c
            .wait_flash(&mut bus, &s, Bound::new(ms(20), ms(1)))
            .await
            .unwrap();
        assert_eq!(report.flags, Flags::TIMEOUT);
        c.stop(&mut bus, &s).await.unwrap();
    });
    println!("lm3644 simulated flash returned to standby");
}

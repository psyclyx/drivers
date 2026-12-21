//! Real I²C repeater under the PHY resource vote.
mod common;
use common::{check_stop, world};
use eusb_repeater::{Config, Controller as Bridge, State as Mode, Tune, regs};
use eusb_repeater_model::{ModelConfig, Repeater};
use exynos_usbdrd::Resource;
use hw::{Instant, time::us};
use i2c::Addr;
use i2c_model::SimI2c;
use usb_pd::typec::Orientation;

#[test]
fn repeater_is_ready_before_utmi_reset() {
    let (s, mut p) = world();
    let address = Addr::new(0x25);
    let mut bus = SimI2c::new(Repeater::new(ModelConfig::default()).bus(address));
    let script = [Tune::byte(regs::E_TX_ADJUST_PORT1, 0x36)];
    let mut bridge = Bridge::new(Config::new(address, &script)).unwrap();
    s.run(bridge.supply(&mut bus, &s, true, true)).unwrap();
    {
        let mut set = async |r, on| {
            if r == Resource::Repeater {
                if on {
                    bridge.start(&mut bus, &s).await.unwrap();
                } else {
                    bridge.stop(&mut bus, &s).await.unwrap();
                }
            }
            s.with_device(|m, _| m.resource(r, on))
        };
        s.run(p.start(&s, Orientation::Cc1, false, &mut set))
            .unwrap();
        assert_eq!(s.now(), Instant::ZERO + us(7558));
        s.run(p.stop(&s, &mut set)).unwrap();
    }
    assert_eq!(bridge.state(), Mode::Disabled);
    let target = bus.bus.target::<Repeater>(address).unwrap();
    assert_eq!(target.get(regs::E_TX_ADJUST_PORT1), 0x36);
    assert_eq!(target.early(), 0);
    check_stop(&s, &mut p);
}

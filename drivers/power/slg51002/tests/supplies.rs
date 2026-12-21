//! An ACPM-controlled supply GPIO and a separate camera I²C adapter.
use gpio::{Bias, Line};
use gs_acpm_model::{CONFIG, Firmware, bind};
use hw::time::ms;
use i2c::Addr;
use i2c_acpm::{Config as BusConfig, Controller as Adapter};
use i2c_acpm_model::Speedy;
use i2c_model::{PauseAfter, SimI2c, TargetBus};
use s2mpg14::{Chip::S2mpg15 as Sub, Controller as Supply, bank::GPIO, pins::Pin};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};
use slg51002::{Config, Controller, Error, Fault, Invalid, PowerLines, Rail, State};
use slg51002_model::{ModelConfig, PmicModel};

const CHANNEL: BusConfig = BusConfig { channel: 3 };
const WIRE: u8 = 8;
const AT: Addr = Addr::new(0x55);
const OFF: Pin = Pin {
    bias: Bias::Down,
    strong: true,
    output: Some(false),
    remote: 0,
};
const LINES: PowerLines<u8> = PowerLines {
    select: Line {
        pin: WIRE,
        active_low: false,
    },
    buck_boost: None,
    buck: None,
    power_up: None,
};
fn camera() -> (SimI2c, Controller) {
    let cfg = ModelConfig::default();
    let b = SimI2c::new(TargetBus::new().with(AT, PmicModel::new(cfg)));
    (b, Controller::new(Config::new(AT, cfg.mode)).unwrap())
}

#[test]
fn managed_signal_over_the_mailbox() {
    let mut firmware = Firmware::new(Speedy::default().with(CHANNEL.channel, bus(Sub)));
    firmware.add(2, gs_acpm::Kind::Queue, 8, 4, true);
    let h = Sim::new(firmware, DMA_BASE);
    let mut ipc = bind(h.mmio(), CONFIG).unwrap();
    ipc.start(&h).unwrap();
    let mut ch = ipc.channel::<4, _>(2, &h).unwrap();
    let mut port = Adapter::new(&mut ch, CHANNEL).unwrap();
    let mut p = Supply::new(config(Sub));
    h.run(p.start(&mut port, &h)).unwrap();
    h.run(p.pin(&mut port, &h, WIRE, OFF)).unwrap();
    let (mut b, mut c) = camera();
    h.run(
        c.power_port(&mut port, &mut p, LINES)
            .power_on(&mut b, &h, &[]),
    )
    .unwrap();
    assert!(h.run(p.get(&mut port, &h, WIRE)).unwrap());
    h.run(c.set_enabled(&mut b, &h, Rail::Ldo2, true)).unwrap();
    assert_eq!(
        h.run(c.power_port(&mut port, &mut p, LINES).suspend(&mut b, &h)),
        Err(Invalid::Busy.into())
    );
    h.run(c.set_enabled(&mut b, &h, Rail::Ldo2, false)).unwrap();
    h.run(c.power_port(&mut port, &mut p, LINES).suspend(&mut b, &h))
        .unwrap();
    assert!(h.run(p.get(&mut port, &h, WIRE)).unwrap());
    h.run(
        c.power_port(&mut port, &mut p, LINES)
            .power_on(&mut b, &h, &[]),
    )
    .unwrap();
    h.run(c.power_port(&mut port, &mut p, LINES).power_off(&mut b, &h))
        .unwrap();
    assert!(!h.run(p.get(&mut port, &h, WIRE)).unwrap());
    assert_eq!(c.state(), State::Stopped);
    h.run(p.stop(&mut port, &h)).unwrap();
    ipc.stop(&h).unwrap();
}

#[test]
fn cancelled_supply_command_must_be_reconciled_before_release() {
    use core::pin::pin;
    use hw::exec::step;
    for at in 1..=3 {
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut pins = SimI2c::new(bus(Sub));
        let mut p = Supply::new(config(Sub));
        h.run(p.start(&mut pins, &h)).unwrap();
        h.run(p.pin(&mut pins, &h, WIRE, OFF)).unwrap();
        let (mut b, mut c) = camera();
        let mut pause = PauseAfter::new(&mut pins, at);
        let mut port = c.power_port(&mut pause, &mut p, LINES);
        assert!(step(pin!(port.power_on(&mut b, &h, &[]))).is_pending());
        assert_eq!(h.run(p.get(&mut pins, &h, WIRE)).unwrap(), at >= 2);
        h.advance(ms(35));
        let since = h.now();
        h.run(c.power_port(&mut pins, &mut p, LINES).power_off(&mut b, &h))
            .unwrap();
        assert_eq!(b.transfers, 0);
        assert_eq!(h.now().since(since), ms(20));
        assert!(!h.run(p.get(&mut pins, &h, WIRE)).unwrap());
    }
}

#[test]
fn ignored_supply_write_must_not_reach_camera() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = SimI2c::new(bus(Sub));
    let mut p = Supply::new(config(Sub));
    h.run(p.start(&mut pins, &h)).unwrap();
    h.run(p.pin(&mut pins, &h, WIRE, OFF)).unwrap();
    let (mut b, mut c) = camera();
    bank(&mut pins.bus, GPIO).ignore = Some(8 + WIRE);
    assert_eq!(
        h.run(
            c.power_port(&mut pins, &mut p, LINES)
                .power_on(&mut b, &h, &[])
        ),
        Err(Error::Device(Fault::Gpio))
    );
    assert_eq!(b.transfers, 0);
    bank(&mut pins.bus, GPIO).ignore = None;
    h.run(
        c.power_port(&mut pins, &mut p, LINES)
            .power_on(&mut b, &h, &[]),
    )
    .unwrap();
    assert!(h.run(p.get(&mut pins, &h, WIRE)).unwrap());
}

#[test]
fn bus_power_futures_are_send_and_bounded() {
    use hw::testing::ZeroMmio;
    use qcom_cci::{Config as HostConfig, Controller as Host, Master::M0, Speed, Timing};
    fn measure(f: impl core::future::Future + Send) -> usize {
        let n = core::mem::size_of_val(&f);
        drop(f);
        n
    }
    gs_acpm_model::with_queue::<4>(|ch| {
        let h = hw::NopHal;
        let input = 37_500_000;
        let cfg = HostConfig::new(input, [Timing::linux(input, Speed::Fast), None]);
        let mut host = Host::new(ZeroMmio, cfg).unwrap();
        let mut bus = host.port(M0);
        let mut adapter = Adapter::new(ch, CHANNEL).unwrap();
        let mut pins = Supply::new(config(Sub));
        let mut ctrl = Controller::new(Config::new(AT, slg51002::Mode::LdoGpio)).unwrap();
        let mut port = ctrl.power_port(&mut adapter, &mut pins, LINES);
        let sizes = [
            measure(port.power_on(&mut bus, &h, &[])),
            measure(port.suspend(&mut bus, &h)),
            measure(port.power_off(&mut bus, &h)),
        ];
        println!("power port {sizes:?}");
        assert!(sizes.iter().all(|&size| size < 4096));
    });
}

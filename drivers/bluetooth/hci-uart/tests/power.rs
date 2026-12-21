//! External pins, power votes, cancellation and low-power handshakes.
mod common;
use bt_hci::{Transport, XportError};
use common::*;
use gpio::Line;
use hci_uart::{
    Error, Fault, Invalid, NoWake, State, Wait,
    bcm::{self, Options},
    command_only,
    qca::{self, Level, Supply},
};
use hci_uart_model::{Pins, Profile};
use hw::{
    Bound, Instant,
    time::{ms, us},
};
use uart::Flow;

const fn wire(pin: u8) -> Line<u8> {
    Line {
        pin,
        active_low: false,
    }
}
const BROADCOM: bcm::Pins<u8> = bcm::Pins {
    enable: wire(1),
    device_wake: Line {
        pin: 2,
        active_low: true,
    },
    host_wake: wire(3),
    timesync: Some(wire(4)),
    latch: Some(wire(5)),
};
fn qca_plan() -> qca::Plan<u8> {
    qca::Plan {
        present: Supply::IO | Supply::CORE | Supply::PA | Supply::XTAL | Supply::CLOCK,
        retention: Supply::CORE,
        enable: Some(wire(0)),
        status: Some(wire(1)),
    }
}
#[test]
fn qca_power_and_retention_order() {
    let (s, mut u) = world(Profile::Qualcomm, 4);
    let mut gpio = Pins::default();
    gpio.levels[1] = true;
    let mut power = qca::Power::new(qca_plan(), qca::PowerTiming::LINUX).unwrap();
    let mut votes = Vec::new();
    let mut vote = async |rail, level| {
        votes.push((rail, level));
        true
    };
    s.run(power.start(&mut u, &s, &mut gpio, &mut vote))
        .unwrap();
    assert_eq!(power.state(), qca::PowerState::On);
    assert_eq!(power.held(), qca_plan().present);
    assert_eq!(u.serial.peer.pulses, [(2400, 0xc0), (115_200, 0xfc)]);
    assert_eq!(u.serial.line(), BOOT);
    assert_eq!(gpio.changes, [(0, false), (0, true)]);
    assert_eq!(s.now().since(Instant::ZERO), ms(201));
    s.run(power.retention(&s, true, &mut vote)).unwrap();
    assert_eq!(power.state(), qca::PowerState::Retained);
    s.run(power.stop(&mut u, &s, &mut gpio, &mut vote)).unwrap();
    assert_eq!(power.state(), qca::PowerState::Off);
    assert_eq!(power.held(), Supply::NONE);
    assert_eq!(
        votes,
        [
            (Supply::IO, Level::Active),
            (Supply::CORE, Level::Active),
            (Supply::PA, Level::Active),
            (Supply::XTAL, Level::Active),
            (Supply::CLOCK, Level::Active),
            (Supply::CORE, Level::Retention),
            (Supply::CORE, Level::Active),
            (Supply::CLOCK, Level::Off),
            (Supply::XTAL, Level::Off),
            (Supply::PA, Level::Off),
            (Supply::CORE, Level::Off),
            (Supply::IO, Level::Off),
        ]
    );
    assert!(!u.serial.peer.powered);
    assert!(!gpio.levels[0]);
}
#[test]
fn clock_rejection_and_partial_release() {
    let (s, mut u) = world(Profile::Qualcomm, 4);
    let mut gpio = Pins::default();
    let mut power = qca::Power::new(qca_plan(), qca::PowerTiming::LINUX).unwrap();
    let r = s.run(power.start(&mut u, &s, &mut gpio, &mut async |rail, _| {
        rail != Supply::CLOCK
    }));
    assert_eq!(r, Err(Error::Device(Fault::Power)));
    assert_eq!(power.held(), qca_plan().present.without(Supply::CLOCK));
    assert_eq!(power.state(), qca::PowerState::Failed);
    let r = s.run(power.stop(&mut u, &s, &mut gpio, &mut async |rail, _| {
        rail != Supply::CORE
    }));
    assert_eq!(r, Err(Error::Device(Fault::Power)));
    assert_eq!(power.held(), Supply::IO | Supply::CORE);
    assert_eq!(u.calls(), 0);
    s.run(power.stop(&mut u, &s, &mut gpio, &mut async |_, _| true))
        .unwrap();
    assert_eq!(power.held(), Supply::NONE);
}
#[test]
fn status_failure_and_external_reset() {
    let (s, mut u) = world(Profile::Qualcomm, 4);
    let mut gpio = Pins::default();
    let mut timing = qca::PowerTiming::LINUX;
    timing.ready = Bound::new(us(50), us(10));
    let mut power = qca::Power::new(qca_plan(), timing).unwrap();
    let r = s.run(power.start(&mut u, &s, &mut gpio, &mut async |_, _| true));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Power,
            ..
        })
    ));
    assert_eq!(power.held(), qca_plan().present);
    u.vanish();
    assert_eq!(
        s.run(power.stop(&mut u, &s, &mut gpio, &mut async |_, _| true)),
        Err(Error::Gone)
    );
    assert_eq!(power.held(), qca_plan().present);
    s.run(power.after_power_off(&s, &mut async |_, _| true))
        .unwrap();
    assert_eq!(power.state(), qca::PowerState::Off);
    assert_eq!(power.held(), Supply::NONE);
}
#[test]
fn cancelled_transitions_can_be_unwound() {
    let (s, mut u) = world(Profile::Qualcomm, 4);
    let mut gpio = Pins::default();
    let mut power = qca::Power::new(qca_plan(), qca::PowerTiming::LINUX).unwrap();
    assert!(
        s.run_within(
            us(30),
            power.start(&mut u, &s, &mut gpio, &mut async |_, _| true)
        )
        .is_none()
    );
    assert_eq!(power.state(), qca::PowerState::Starting);
    s.run(power.stop(&mut u, &s, &mut gpio, &mut async |_, _| true))
        .unwrap();
    assert_eq!(power.state(), qca::PowerState::Off);
    let mut radio = bcm::Power::new(BROADCOM, bcm::PowerTiming::LINUX).unwrap();
    assert!(s.run_within(us(50), radio.start(&mut gpio, &s)).is_none());
    s.run(radio.stop(&mut gpio, &s)).unwrap();
    assert_eq!(radio.state(), bcm::PowerState::Off);
    assert!(!gpio.levels[1]);
    assert!(gpio.levels[2]);
}

#[test]
fn nitrous_latch_wake_hold_and_sync_fifo() {
    let (s, _) = world(Profile::Broadcom, 8);
    let mut gpio = Pins::default();
    let mut radio = bcm::Power::new(BROADCOM, bcm::PowerTiming::LINUX).unwrap();
    let handle = radio.irq_handle();
    assert!(!radio.on_irq(handle.timesync(s.now()).unwrap()));
    s.run(radio.start(&mut gpio, &s)).unwrap();
    assert_eq!(radio.state(), bcm::PowerState::On);
    assert!(!radio.on_irq(handle.timesync(s.now()).unwrap()));
    let handle = radio.irq_handle();
    assert_eq!(s.now().since(Instant::ZERO), us(40_004));
    assert_eq!(
        gpio.changes,
        [
            (1, false),
            (5, false),
            (5, true),
            (5, false),
            (1, true),
            (5, false),
            (5, true),
            (5, false),
            (2, false)
        ]
    );
    gpio.levels[3] = true;
    assert!(radio.on_irq(handle.take_irq(&gpio, s.now()).unwrap()));
    s.advance(ms(2000));
    assert!(radio.host_busy(s.now()));
    gpio.levels[3] = false;
    assert!(radio.on_irq(handle.take_irq(&gpio, s.now()).unwrap()));
    assert!(radio.host_busy(s.now()));
    s.advance(ms(1000));
    assert!(!radio.host_busy(s.now()));
    let base = s.now();
    for n in 0..17 {
        assert_eq!(radio.on_irq(handle.timesync(base + us(n)).unwrap()), n < 16);
    }
    for n in 0..16 {
        assert_eq!(radio.timestamp(), Some(base + us(n)));
    }
    assert_eq!(radio.timestamp(), None);
    s.run(radio.stop(&mut gpio, &s)).unwrap();
    assert_eq!(radio.state(), bcm::PowerState::Off);
    assert!(!gpio.levels[1] && gpio.levels[2]);
}
#[test]
fn runtime_idle_reassert_and_system_wake() {
    let (s, mut u) = world(Profile::Broadcom, 16);
    let mut gpio = Pins::default();
    let mut radio = bcm::Power::new(BROADCOM, bcm::PowerTiming::LINUX).unwrap();
    s.run(radio.start(&mut gpio, &s)).unwrap();
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.probe_bcm(&mut u, &s, None)).unwrap();
    let options = Options {
        sleep: Some(BROADCOM.sleep_mode()),
        ..Options::linux(HIGH)
    };
    s.run(c.load_bcm(&mut u, &s, None, options)).unwrap();
    assert_eq!(
        s.run(c.port(&mut u, &s, command_only, NoWake).open(&s)),
        Err(XportError::NoEndpoint)
    );
    {
        let mut port = c.port(&mut u, &s, command_only, radio.wake(&mut gpio));
        s.run(port.open(&s)).unwrap();
        s.advance(ms(3));
        port.service_tx().unwrap();
    }
    assert!(gpio.levels[2]);
    let commands = u.serial.peer.commands.len();
    {
        let mut port = c.port(&mut u, &s, command_only, radio.wake(&mut gpio));
        s.run(port.send_command(&s, &[3, 0x0c, 0])).unwrap();
    }
    assert!(!gpio.levels[2]);
    assert_eq!(u.serial.peer.commands.len(), commands);
    s.advance(us(50));
    {
        let mut port = c.port(&mut u, &s, command_only, radio.wake(&mut gpio));
        port.service_tx().unwrap();
        assert!(port.recv(&s).unwrap().is_some());
    }
    gpio.levels[3] = true;
    {
        let mut port = c.port(&mut u, &s, command_only, radio.wake(&mut gpio));
        assert_eq!(
            s.run(port.suspend(&s, |_| {})),
            Err(Error::Invalid(Invalid::State))
        );
    }
    gpio.levels[3] = false;
    let edge = radio.irq_handle().take_irq(&gpio, s.now()).unwrap();
    assert!(radio.on_irq(edge));
    s.advance(ms(1000));
    {
        let mut port = c.port(&mut u, &s, command_only, radio.wake(&mut gpio));
        s.run(port.suspend(&s, |_| {})).unwrap();
        assert_eq!(port.controller().state(), State::Suspended);
    }
    assert_eq!(u.serial.line().flow, Flow::Hold);
    assert!(gpio.levels[2]);
    {
        let mut port = c.port(&mut u, &s, command_only, radio.wake(&mut gpio));
        s.run(port.resume(&s)).unwrap();
        s.run(port.close(&s)).unwrap();
    }
    assert_eq!(u.serial.line().flow, Flow::RtsCts);
    assert!(!gpio.levels[2]);
}
#[test]
fn wiring_preflight_and_disappearance() {
    let mut pins = BROADCOM;
    pins.enable = pins.host_wake;
    assert!(matches!(
        bcm::Power::new(pins, bcm::PowerTiming::LINUX),
        Err(Error::Invalid(Invalid::Wake))
    ));
    let mut plan = qca_plan();
    plan.retention = Supply::CLOCK;
    assert!(matches!(
        qca::Power::new(plan, qca::PowerTiming::LINUX),
        Err(Error::Invalid(Invalid::Policy))
    ));
    let (s, _) = world(Profile::Broadcom, 16);
    let mut gpio = Pins {
        gone: true,
        ..Pins::default()
    };
    let mut power = bcm::Power::new(BROADCOM, bcm::PowerTiming::LINUX).unwrap();
    assert_eq!(s.run(power.start(&mut gpio, &s)), Err(Error::Gone));
    assert_eq!(power.state(), bcm::PowerState::Failed);
}
#[test]
fn park_drains_trailing_events_and_aborts_on_wake_race() {
    struct Race<'a>(&'a mut Vec<bool>, u8);
    impl hci_uart::Wake for Race<'_> {
        fn available(&self) -> bool {
            true
        }
        fn set(&mut self, active: bool) -> hci_uart::Result<()> {
            self.0.push(active);
            Ok(())
        }
        fn busy(&mut self, _: Instant) -> hci_uart::Result<bool> {
            self.1 += 1;
            Ok(self.1 == 2)
        }
    }
    let (s, mut u) = world(Profile::Broadcom, 16);
    let mut buffers = Buffers::new();
    let mut c = buffers.controller();
    s.run(c.probe_bcm(&mut u, &s, None)).unwrap();
    let options = Options {
        sleep: Some(BROADCOM.sleep_mode()),
        ..Options::linux(HIGH)
    };
    s.run(c.load_bcm(&mut u, &s, None, options)).unwrap();
    u.serial.rx.extend([4, 0xff, 1, 7, 4, 0xff, 1, 8]);
    let mut events = Vec::new();
    let mut changes = Vec::new();
    {
        let mut port = c.port(&mut u, &s, command_only, Race(&mut changes, 0));
        s.run(port.open(&s)).unwrap();
        let result = s.run(port.suspend(&s, |packet| events.push(packet.bytes[2])));
        assert_eq!(result, Err(Error::Invalid(Invalid::State)));
        assert_eq!(port.controller().state(), State::Running);
    }
    assert_eq!(events, [7, 8]);
    assert_eq!(changes, [false, true]);
    assert_eq!(u.serial.line().flow, Flow::RtsCts);
}
#[test]
fn qca_interruptions_reconcile_the_last_supply_change() {
    for at in 0..=36 {
        let (s, mut u) = world(Profile::Qualcomm, 4);
        let mut lines = Pins::default();
        lines.levels[1] = true;
        let mut plan = qca_plan();
        plan.retention = plan.present.without(Supply::CLOCK);
        let mut power = qca::Power::new(plan, qca::PowerTiming::LINUX).unwrap();
        let mut cut = sim::Interruption::new(at);
        let mut levels = [Level::Off; 6];
        let result = s.run_within(ms(500), async {
            let mut vote = async |rail: Supply, level| {
                cut.around(|| {
                    levels[rail.0.trailing_zeros() as usize] = level;
                    true
                })
                .await
            };
            power.start(&mut u, &s, &mut lines, &mut vote).await?;
            power.retention(&s, true, &mut vote).await?;
            power.retention(&s, true, &mut vote).await?;
            power.retention(&s, false, &mut vote).await?;
            power.stop(&mut u, &s, &mut lines, &mut vote).await
        });
        if at == 0 {
            assert_eq!(result, Some(Ok(())));
            assert_eq!(cut.count(), 36);
        } else {
            assert!(cut.hit() && result.is_none());
            s.run(
                power.stop(&mut u, &s, &mut lines, &mut async |rail: Supply, level| {
                    levels[rail.0.trailing_zeros() as usize] = level;
                    true
                }),
            )
            .unwrap();
        }
        assert_eq!(power.held(), Supply::NONE);
        assert_eq!(power.state(), qca::PowerState::Off);
        assert_eq!(levels, [Level::Off; 6], "at {at}");
    }
}

#[test]
fn nonzero_wait_must_have_a_poll_interval() {
    let bad = Bound::new(ms(5), ms(0));
    let mut timing = qca::PowerTiming::LINUX;
    timing.transfer = bad;
    assert!(matches!(
        qca::Power::new(qca_plan(), timing),
        Err(Error::Invalid(Invalid::Policy))
    ));
    let mut config = fast();
    config.timeouts.output = bad;
    let mut buffers = Buffers::new();
    assert!(matches!(
        hci_uart::Controller::new(&mut buffers.rx, &mut buffers.tx, config),
        Err(Error::Invalid(Invalid::Policy))
    ));
}

#[test]
fn retention_retains_the_voltage_ceiling_and_enable() {
    use regulator::demand::Demand;
    let voltage = Some((700_000, 1_000_000));
    let load = Some(30_000);
    let active = Demand {
        voltage,
        load_ua: load,
        ..Demand::ON
    };
    assert_eq!(qca::Level::Active.demand(voltage, load), active);
    assert_eq!(
        qca::Level::Retention.demand(voltage, load),
        active.relaxed()
    );
    assert_eq!(qca::Level::Off.demand(voltage, load), Demand::OFF);
    assert_eq!(qca::Level::Retention.demand(None, None), Demand::ON);
}

#[test]
fn sampled_output_mismatch_stops_the_transition() {
    struct Stuck(Pins, u8);
    impl gpio::Gpio for Stuck {
        type Pin = u8;
        type Error = hw::Kind;
        fn set(&mut self, pin: u8, high: bool) -> Result<(), hw::Kind> {
            if pin == self.1 {
                Ok(())
            } else {
                self.0.set(pin, high)
            }
        }
        fn get(&self, pin: u8) -> Result<bool, hw::Kind> {
            self.0.get(pin)
        }
    }
    let (s, _) = world(Profile::Broadcom, 8);
    let mut bank = Stuck(Pins::default(), BROADCOM.latch.unwrap().pin);
    let mut bt = bcm::Power::new(BROADCOM, bcm::PowerTiming::LINUX).unwrap();
    assert_eq!(s.run(bt.start(&mut bank, &s)), Err(Fault::Gpio.into()));
    assert_eq!(bt.state(), bcm::PowerState::Failed);
    assert!(!bank.0.levels[1]);
    bank.1 = u8::MAX;
    s.run(bt.stop(&mut bank, &s)).unwrap();
    s.run(bt.start(&mut bank, &s)).unwrap();
    bank.1 = BROADCOM.device_wake.pin;
    assert_eq!(s.run(bt.stop(&mut bank, &s)), Err(Fault::Gpio.into()));
    assert!(bank.0.levels[1]);
    bank.1 = u8::MAX;
    s.run(bt.stop(&mut bank, &s)).unwrap();

    let (s, mut u) = world(Profile::Qualcomm, 4);
    bank.1 = 0;
    let mut power = qca::Power::new(qca_plan(), qca::PowerTiming::LINUX).unwrap();
    let mut vote = async |_, _| true;
    assert_eq!(
        s.run(power.start(&mut u, &s, &mut bank, &mut vote)),
        Err(Fault::Gpio.into())
    );
    assert_eq!(power.state(), qca::PowerState::Failed);
    assert_eq!(power.held(), qca_plan().present);
    bank.1 = u8::MAX;
    s.run(power.stop(&mut u, &s, &mut bank, &mut vote)).unwrap();
    assert_eq!(power.held(), Supply::NONE);
}

proptest::proptest! {
    #[test]
    fn ordered_host_and_sync_captures(events in proptest::collection::vec((0_u8..80,proptest::bool::ANY,proptest::bool::ANY),1..48)) {
        let (s,_)=world(Profile::Broadcom,8);
        let mut gpio=Pins::default();
        let mut radio=bcm::Power::new(BROADCOM,bcm::PowerTiming::LINUX).unwrap();
        s.run(radio.start(&mut gpio,&s)).unwrap();
        let handle = radio.irq_handle();
        let mut host_at=s.now();
        let mut asserted=false;
        let mut times=Vec::new();
        for (delta,host,on) in events {
            let at=s.now()+ms(u64::from(delta));
            if host {
                gpio.levels[usize::from(BROADCOM.host_wake.pin)]=on;
                let accepted=at>=host_at;
                if accepted {
                    host_at=at;
                    asserted=on;
                }
                assert_eq!(radio.on_irq(handle.take_irq(&gpio,at).unwrap()),accepted);
                assert_eq!(radio.host_busy(s.now()+ms(2000)),asserted);
            } else {
                let accepted=times.len()<16 && times.last().is_none_or(|prev| at>=*prev);
                if accepted { times.push(at); }
                assert_eq!(radio.on_irq(handle.timesync(at).unwrap()),accepted);
            }
        }
        for at in times { assert_eq!(radio.timestamp(), Some(at)); }
        assert_eq!(radio.timestamp(),None);
        s.run(radio.stop(&mut gpio,&s)).unwrap();
        s.run(radio.start(&mut gpio,&s)).unwrap();
        assert!(!radio.on_irq(handle.timesync(s.now()).unwrap()));
        gpio.levels[usize::from(BROADCOM.host_wake.pin)]=true;
        assert!(!radio.on_irq(handle.take_irq(&gpio,s.now()).unwrap()));
        assert!(!radio.host_busy(s.now()));
    }
}

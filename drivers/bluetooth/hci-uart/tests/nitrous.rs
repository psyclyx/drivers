//! IRQ handoff and timed hold across separate GPIO banks.
use exynos_pinctrl::{Controller, Group};
use exynos_pinctrl_model::PinModel;
use gpio::{
    Line,
    output::{
        Pair,
        Pin::{First, Second},
    },
};
use hci_uart::{
    Error, Invalid,
    bcm::{Event, Pins, Power, PowerState, PowerTiming},
};
use hw::{Instant, time::ms};
use sim::{DMA_BASE, Sim};

fn line<P>(pin: P, active_low: bool) -> Line<P> {
    Line { pin, active_low }
}

#[test]
fn host_and_timestamp_edges_on_the_wake_bank() {
    for low in [false, true] {
        let outputs = Group::Peric0;
        let inputs = Group::Alive;
        let s = Sim::new(PinModel::new(outputs), DMA_BASE);
        let bank = Sim::new(PinModel::new(inputs), DMA_BASE);
        let mut a = Controller::new(s.mmio(), outputs);
        let mut b = Controller::new(bank.mmio(), inputs);
        let capture = b.irq_handle();
        let mut lines = Pair(&mut a, &mut b);
        let host = inputs.pin(0, 2).unwrap();
        let time = inputs.pin(0, 1).unwrap();
        let set = |pin, on| bank.with_device(|m, _| m.input(pin, on ^ low));
        let out = |bit| line(First(outputs.pin(0, bit).unwrap()), false);
        let pins = Pins {
            enable: out(0),
            device_wake: out(2),
            host_wake: line(Second(host), low),
            timesync: Some(line(Second(time), low)),
            latch: Some(out(3)),
        };
        let mut radio = Power::new(pins, PowerTiming::LINUX).unwrap();
        assert_eq!(radio.arm(&mut lines, s.now()), Err(Invalid::State.into()));
        radio.claim(&mut lines).unwrap();
        assert!(!pins.enable.read(&lines).unwrap());
        assert!(pins.latch.unwrap().read(&lines).unwrap());
        s.run(radio.start(&mut lines, &s)).unwrap();
        assert!(!pins.latch.unwrap().read(&lines).unwrap());
        set(host, true);
        set(time, false);
        radio.arm(&mut lines, s.now()).unwrap();
        assert!(radio.armed());
        assert!(radio.host_busy(s.now()));
        assert_eq!(radio.hold_until(s.now()), None);
        assert_eq!(
            s.run(radio.stop(&mut lines, &s)),
            Err(Invalid::State.into())
        );
        let irq = radio.irq_handle();
        let at = s.now();
        set(host, false);
        set(time, true);
        assert!(bank.irq_asserted());
        assert!(capture.take_irq(host).unwrap());
        let event = irq
            .sample(at, |pin| match pin {
                First(_) => panic!(),
                Second(wire) => capture.level(wire),
            })
            .unwrap();
        assert_eq!(event.event(), Event::Host(false, at));
        assert!(radio.on_irq(event));
        assert!(capture.take_irq(time).unwrap());
        assert!(radio.on_irq(irq.timesync(at).unwrap()));
        assert_eq!(radio.timestamp(), Some(at));
        assert_eq!(radio.hold_until(at), Some(at + ms(1000)));
        s.advance(ms(1000));
        assert!(!radio.host_busy(s.now()));
        // Pulse while the worker holds both GPIOs for an RTS handoff.
        set(host, true);
        set(host, false);
        assert!(radio.check_host(&mut lines, s.now()).unwrap());
        assert!(!bank.irq_asserted());
        assert_eq!(radio.hold_until(s.now()), Some(s.now() + ms(1000)));
        s.advance(ms(1000));
        assert!(!radio.check_host(&mut lines, s.now()).unwrap());
        radio.mask(&mut lines).unwrap();
        assert!(!radio.on_irq(irq.timesync(s.now()).unwrap()));
        set(host, true);
        assert!(!bank.irq_asserted());
        radio.arm(&mut lines, s.now()).unwrap();
        assert!(radio.host_busy(s.now()));
        // Even a capture carrying the same instant as a valid new one
        // must not escape its original interrupt session.
        assert!(!radio.on_irq(irq.timesync(s.now()).unwrap()));
        let current = radio.irq_handle();
        assert!(radio.on_irq(current.timesync(s.now()).unwrap()));
        assert_eq!(radio.timestamp(), Some(s.now()));
        radio.mask(&mut lines).unwrap();
        s.run(radio.stop(&mut lines, &s)).unwrap();
        assert_eq!(radio.state(), PowerState::Off);
        assert_eq!(radio.hold_until(Instant::ZERO), None);
    }
}

#[test]
fn second_controller_removed_during_irq_setup() {
    let a = Group::Alive;
    let b = Group::Peric0;
    let s = Sim::new(PinModel::new(a), DMA_BASE);
    let bank = Sim::new(PinModel::new(b), DMA_BASE);
    let mut first = Controller::new(s.mmio(), a);
    let mut second = Controller::new(bank.mmio(), b);
    let mut lines = Pair(&mut first, &mut second);
    let wire = |n| line(First(a.pin(0, n).unwrap()), false);
    let pins = Pins {
        enable: wire(0),
        device_wake: wire(1),
        host_wake: wire(2),
        timesync: Some(line(Second(b.pin(0, 0).unwrap()), false)),
        latch: None,
    };
    let mut radio = Power::new(pins, PowerTiming::LINUX).unwrap();
    radio.claim(&mut lines).unwrap();
    s.run(radio.start(&mut lines, &s)).unwrap();
    bank.with_device(|m, _| m.vanish());
    assert_eq!(radio.arm(&mut lines, s.now()), Err(Error::Gone));
    assert!(!radio.armed());
    assert_eq!(
        s.run(radio.stop(&mut lines, &s)),
        Err(Invalid::State.into())
    );
    let restored = Sim::new(PinModel::new(b), DMA_BASE);
    let mut other = Controller::new(restored.mmio(), b);
    let mut lines = Pair(&mut first, &mut other);
    radio.mask(&mut lines).unwrap();
    s.run(radio.stop(&mut lines, &s)).unwrap();
    assert_eq!(radio.state(), PowerState::Off);
}

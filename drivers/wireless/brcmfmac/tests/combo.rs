//! WBRC sequencing on two independently powered radio functions.
mod common;
use brcmfmac::{
    Device, Error, Fault, Flow, Invalid, Signals, Slot, Timing, Wake,
    combo::{
        Coordinator,
        Radio::{Bluetooth, Wlan},
        Status,
    },
    signals::HostMode,
};
use common::{DEPTHS, image, world};
use exynos_pinctrl::{Controller, Group, Pin};
use exynos_pinctrl_model::PinModel;
use gpio::{
    Direction, Line,
    output::{
        Pair,
        Pin::{First, Second},
    },
};
use hci_uart::{Config, bcm, wire::bcm::Hcd};
use hci_uart_model::{Model, ModelConfig, Profile};
use hw::{
    Kind,
    time::{ms, us},
};
use probe::{Faulty, Removal};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Interruption, Sim};

fn line<P>(pin: P) -> Line<P> {
    Line {
        pin,
        active_low: false,
    }
}

fn bank(group: Group) -> Sim<PinModel> {
    Sim::new(PinModel::new(group), DMA_BASE)
}

fn pin(n: u8) -> Pin {
    Group::Peric0.pin(0, n).unwrap()
}

#[test]
fn wlan_firmware_precedes_bluetooth_and_fatal_reset_orders_shutdown() {
    let (s, mut c, p) = world();
    let mut flows = [Flow::EMPTY; 1];
    let mut slots = [Slot::EMPTY; 4];
    let power = bank(Group::Peric0);
    let wake = bank(Group::Alive);
    let mut io = Controller::new(power.mmio(), Group::Peric0);
    let mut irq = Controller::new(wake.mmio(), Group::Alive);
    let mut gpio = Pair(&mut io, &mut irq);
    let host = |n| line(Second(Group::Alive.pin(0, n).unwrap()));
    let output = |n| line(First(pin(n)));
    let wifi = Signals {
        enable: output(0),
        device: Some(output(1)),
        host: Some(host(0)),
        timing: Timing::LINUX,
    };
    wifi.claim(&mut gpio).unwrap();
    let pins = bcm::Pins {
        enable: output(2),
        device_wake: output(3),
        host_wake: host(1),
        timesync: Some(host(2)),
        latch: Some(output(4)),
    };
    for out in [2, 3, 4] {
        gpio.set_direction(First(pin(out)), Some(false)).unwrap();
    }
    let mut bt = bcm::Power::new(pins, bcm::PowerTiming::LINUX).unwrap();
    let mut rx = [0; 1028];
    let mut tx = [0; 1029];
    let mut uart = Model::new(ModelConfig::new(Profile::Broadcom));
    let line = uart::Line::new(115_200, uart::Flow::RtsCts);
    let mut hci = hci_uart::Controller::new(&mut rx, &mut tx, Config::linux(line)).unwrap();
    let gap = Coordinator::BCM4390_GAP;
    let mut coordinator = Coordinator::new(gap);
    assert_eq!(
        s.run(coordinator.start(&s, Bluetooth, async || Ok::<_, Kind>(()))),
        Err(Invalid::State.into())
    );
    let start = s.now();
    let mut radio = s
        .run(coordinator.start(&s, Wlan, async || {
            assert!(s.now().since(start) >= gap);
            wifi.power_on(&s, &mut gpio).await?;
            c.prepare(&s, &p).await?;
            c.boot(&s, &p, &image()).await?;
            let mut device = Device::new(c, s.alloc(4096, 128), &mut flows, &mut slots);
            device.start(&s, DEPTHS, Wake::InBand)?;
            Ok::<_, Error>(device)
        }))
        .unwrap();

    let start = s.now();
    let info = s
        .run(coordinator.start(&s, Bluetooth, async || {
            assert!(s.now().since(start) >= gap);
            bt.start(&mut gpio, &s).await?;
            hci.probe_bcm(&mut uart, &s, None).await?;
            let patch = Hcd::parse(&[
                0x4c, 0xfc, 5, 0, 0, 0, 0, 4, 0x4e, 0xfc, 4, 255, 255, 255, 255,
            ])?;
            let opt = bcm::Options {
                sleep: Some(pins.sleep_mode()),
                ..bcm::Options::linux(3_000_000)
            };
            hci.load_bcm(&mut uart, &s, Some(patch), opt).await
        }))
        .unwrap();
    assert_eq!(hci.detected(), Some(info));
    assert!(pins.enable.read(&gpio).unwrap());
    assert!(wifi.enable.read(&gpio).unwrap());
    s.with_device(|m, cx| m.indicate(cx, 1 << 28));
    assert_eq!(
        radio.poll(&s, brcmfmac::Ring::Control),
        Err(Fault::Halt.into())
    );
    assert!(coordinator.fatal());
    assert_eq!(
        s.run(coordinator.stop(Wlan, async || Ok::<_, Kind>(()))),
        Err(Invalid::Busy.into())
    );
    s.run(coordinator.stop(Bluetooth, async || {
        bt.stop(&mut gpio, &s).await?;
        hci.after_reset(&s);
        Ok::<_, hci_uart::Error>(())
    }))
    .unwrap();
    assert!(!pins.enable.read(&gpio).unwrap());
    s.run(coordinator.stop(Wlan, async || {
        radio.stop(&s, &p).await?;
        wifi.power_off(&s, &mut gpio).await
    }))
    .unwrap();
    assert!(!wifi.enable.read(&gpio).unwrap());
    assert_eq!(coordinator.status(Wlan), Status::Off);
    assert_eq!(coordinator.status(Bluetooth), Status::Off);
}

#[test]
fn cancellation_never_reports_an_unconfirmed_radio_ready() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    for at in 0..=8 {
        let mut cut = Interruption::new(at);
        let mut c = Coordinator::new(us(3));
        let mut on = [false; 2];
        let r = s.run_within(ms(1), async {
            for (i, radio) in [Wlan, Bluetooth].into_iter().enumerate() {
                c.start(&s, radio, async || {
                    cut.around(|| on[i] = true).await;
                    Ok::<_, Kind>(())
                })
                .await?;
            }
            for (i, radio) in [Wlan, Bluetooth].into_iter().enumerate() {
                c.stop(radio, async || {
                    cut.around(|| on[i] = false).await;
                    Ok::<_, Kind>(())
                })
                .await?;
            }
            Ok::<_, Error>(())
        });
        if at == 0 {
            assert_eq!(r, Some(Ok(())));
            assert_eq!(cut.count(), 8);
        } else {
            assert!(cut.hit());
            assert_eq!(r, None);
            assert!(!c.can_start(Bluetooth) && !c.can_start(Wlan));
            let i = ((at - 1) / 2) % 2;
            let radio = [Wlan, Bluetooth][i];
            assert_eq!(c.status(radio), Status::Recover);
            assert_eq!(
                s.run(c.stop(radio, async || Err(Kind::Gone))),
                Err(Error::Gone)
            );
            assert_eq!(c.status(radio), Status::Recover);
            s.run(c.stop(radio, async || {
                on[i] = false;
                Ok::<_, Kind>(())
            }))
            .unwrap();
        }
        for (i, radio) in [Wlan, Bluetooth].into_iter().enumerate() {
            assert_eq!(on[i], c.status(radio) == Status::On);
        }
    }
}

#[test]
fn interrupted_guard_does_not_require_a_shutdown() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Coordinator::new(ms(5));
    let r = s.run_within(ms(1), c.start(&s, Wlan, async || Ok::<_, Kind>(())));
    assert_eq!(r, None);
    assert_eq!(c.status(Wlan), Status::Off);
    assert_eq!(
        s.run(c.start(&s, Wlan, async || Err::<(), _>(Kind::Timeout))),
        Err(Fault::Radio {
            radio: Wlan,
            kind: Kind::Timeout
        }
        .into())
    );
    assert_eq!(c.status(Wlan), Status::Recover);
}

fn signals(low: bool) -> Signals<Pin> {
    Signals {
        enable: line(pin(0)),
        device: Some(line(pin(1))),
        host: Some(Line {
            pin: pin(2),
            active_low: low,
        }),
        timing: Timing::LINUX,
    }
}
#[test]
fn host_irq_both_modes_and_polarities() {
    for low in [false, true] {
        for mode in [HostMode::Edge, HostMode::Level] {
            let s = bank(Group::Peric0);
            let mut g = Controller::new(s.mmio(), Group::Peric0);
            let wires = signals(low);
            let drive = |high| s.with_device(|m, _| m.input(pin(2), high));
            wires.claim(&mut g).unwrap();
            drive(!low);
            assert!(wires.arm_host(&mut g, mode).unwrap());
            wires.mask_host(&mut g).unwrap();
            drive(low);
            assert!(!wires.arm_host(&mut g, mode).unwrap());
            drive(!low);
            assert!(s.irq_asserted());
            if mode == HostMode::Edge {
                drive(low);
            }
            assert!(wires.take_host(&mut g).unwrap());
            assert_eq!(s.irq_asserted(), mode == HostMode::Level);
            wires.mask_host(&mut g).unwrap();
            assert!(!s.irq_asserted());
        }
    }
}
#[test]
fn aliased_lines_rejected_without_access() {
    let s = bank(Group::Peric0);
    let mut g = Controller::new(s.mmio(), Group::Peric0);
    let mut wires = signals(false);
    wires.host = wires.device;
    assert_eq!(wires.claim(&mut g), Err(Invalid::Config.into()));
    assert_eq!(s.records(), []);
}
#[test]
fn signal_removal_sweep() {
    let run = |at| {
        let s = bank(Group::Peric0);
        let rem = Removal::after(at);
        let mut g = Controller::new(Faulty::new(s.mmio(), &rem), Group::Peric0);
        let wires = signals(false);
        let result = s
            .run_within(ms(300), async {
                wires.claim(&mut g)?;
                wires.power_on(&s, &mut g).await?;
                wires.device_wake(&mut g, true)?;
                wires.arm_host(&mut g, HostMode::Edge)?;
                s.with_device(|m, _| m.input(pin(2), true));
                wires.take_host(&mut g)?;
                wires.mask_host(&mut g)?;
                wires.power_off(&s, &mut g).await
            })
            .unwrap();
        if rem.lost_reads() == 0 {
            result.unwrap();
        } else {
            assert_eq!(result, Err(Error::Gone), "access {at}");
        }
        rem.accesses()
    };
    let count = run(u64::MAX);
    println!("signal removal {count}");
    assert!(count > 30);
    for k in 0..=count {
        run(k);
    }
}

proptest! {
    #[test]
    fn interlocked_sequences(commands in proptest::collection::vec(0_u8..6, 0..40)){
        let s=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut c=Coordinator::new(us(1));
        for x in commands{
            let radio=if x&1==0{Wlan}else{Bluetooth};
            let bt=c.status(Bluetooth);
            let wl=c.status(Wlan);
            match x {
                0|1 => {
                    let expected=if radio==Bluetooth{bt==Status::Off && wl==Status::On}
                        else {wl==Status::Off && bt!=Status::Recover};
                    let r=s.run(c.start(&s,radio,async || Ok::<_,Kind>(())));
                    prop_assert_eq!(r.is_ok(),expected);
                    if expected{prop_assert_eq!(c.status(radio),Status::On);}
                },
                2|3=>{
                    let r=s.run(c.stop(radio,async || Ok::<_,Kind>(())));
                    prop_assert_eq!(r.is_err(),radio==Wlan && bt==Status::Recover && wl!=Status::Off);
                },
                _=>{
                    prop_assert_eq!(c.fatal(),bt!=Status::Off);
                    prop_assert_eq!(c.status(Wlan),Status::Recover);
                }
            }
        }
    }
}

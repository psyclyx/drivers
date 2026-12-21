//! External GPIO selection before data, cancellation and release.
use hw::{Diag, Kind, NopHal, Sleep, testing::assert_send, time::us};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi::{
    Client, Mode, Select, Spi, Transfer, Word, Words,
    external::{Config, Preflight, Select as Line, State},
};
use spi_model::{Fault, Loopback, SimSpi, TargetBus};

const DEVICE: Client = Client {
    cs: 3,
    max_hz: 10_000_000,
    mode: Mode::Mode3,
};
const CONFIG: Config = Config {
    cs: DEVICE.cs,
    setup: us(5),
    hold: us(4),
};
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn bus() -> SimSpi {
    SimSpi::new(TargetBus::default().with(DEVICE.cs, Loopback))
}
const DRIVE: fn(bool) -> Result<(), Kind> = |_| Ok(());
proptest! {
    #[test]
    fn one_assertion_for_all_phases(
        header in prop::collection::vec(any::<u8>(),0..32),
        body in prop::collection::vec(any::<u8>(),1..128),
        width in 0..3u8,
        setup in 0..64u64,
        hold in 0..64u64,
    ) {
        let sim=world();
        let mut bus=bus();
        let mut sel = Line::new(Config{setup:us(setup),hold:us(hold),..CONFIG});
        let mut trace=vec![];
        let mut out=vec![0;body.len()];
        let word=match width {
            0=>Word::Byte, 1=>Word::Le16, _=>Word::Be32,
        };
        let mut port = sel.port(&mut bus, |on|{
            trace.push((on,sim.now().as_nanos()));
            Ok::<(),Kind>(())
        });
        let mut ops=[Transfer::Write(&header), Transfer::Duplex(&body,&mut out)];
        let result=sim.run(port.transfer_words(&sim, DEVICE,word,&mut ops));
        if header.len().is_multiple_of(word.bytes()) && body.len().is_multiple_of(word.bytes()) {
            prop_assert_eq!(result, Ok(()));
            prop_assert_eq!(out, body);
            prop_assert_eq!(trace,[(true,0),(false,(setup+hold)*1000)]);
            prop_assert_eq!(bus.bus.messages.len(),1);
        }else{
            prop_assert_eq!(result, Err(Kind::Invalid));
            prop_assert_eq!(trace.len(),0);
            prop_assert_eq!(bus.bus.messages.len(),0);
        }
        prop_assert_eq!(sel.state(),State::Idle);
    }
}

#[test]
fn preflight_and_clockless() {
    let sim = world();
    let mut bus = bus();
    let mut sel = Line::new(CONFIG);
    let mut levels = vec![];
    let mut port = sel.port(&mut bus, |level| {
        levels.push(level);
        DRIVE(level)
    });
    let wrong = Client { cs: 5, ..DEVICE };
    let slow = Client {
        max_hz: 0,
        ..DEVICE
    };
    assert_eq!(
        sim.run(wrong.write(&mut port, &sim, &[1])),
        Err(Kind::Unsupported)
    );
    assert_eq!(
        sim.run(slow.write(&mut port, &sim, &[1])),
        Err(Kind::Invalid)
    );
    assert_eq!(
        sim.run(DEVICE.write(&mut port, &sim, &[])),
        Err(Kind::Invalid)
    );
    assert_eq!(
        sim.run(port.transfer(&sim, DEVICE, &mut [Transfer::Duplex(&[1], &mut [0; 3])])),
        Err(Kind::Invalid)
    );
    port.set_cs(&sim, DEVICE, true).unwrap();
    assert_eq!(port.set_cs(&sim, DEVICE, true), Err(Kind::Invalid));
    assert_eq!(port.set_cs(&sim, wrong, false), Err(Kind::Invalid));
    assert_eq!(
        sim.run(DEVICE.write(&mut port, &sim, &[1])),
        Err(Kind::Invalid)
    );
    port.set_cs(&sim, DEVICE, false).unwrap();
    port.set_cs(&sim, DEVICE, false).unwrap();
    assert_eq!(levels, [true, false]);
    assert_eq!(sim.now(), hw::Instant::ZERO);
    assert_eq!(bus.bus.messages.len(), 0);
    bus.vanish();
    let mut port = sel.port(&mut bus, |_| -> Result<(), Kind> { panic!() });
    assert_eq!(
        sim.run(DEVICE.write(&mut port, &sim, &[1])),
        Err(Kind::Gone)
    );
    assert_eq!(port.set_cs(&sim, DEVICE, true), Err(Kind::Gone));
    assert_eq!(sel.state(), State::Idle);
}

#[test]
fn failure_preserves_release_obligation() {
    let sim = world();
    for fail in [None, Some(Kind::Device), Some(Kind::Gone)] {
        for failed_release in [false, true] {
            let mut bus = bus();
            let mut sel = Line::new(CONFIG);
            bus.inject(Fault::FailAfter(1));
            let mut edges = vec![];
            let mut port = sel.port(&mut bus, |level| {
                edges.push(level);
                if level {
                    fail.map_or(Ok(()), Err)
                } else if failed_release {
                    Err(Kind::Gone)
                } else {
                    Ok(())
                }
            });
            let expected = if failed_release {
                Kind::Gone
            } else {
                fail.unwrap_or(Kind::Device)
            };
            assert_eq!(
                sim.run(DEVICE.write(&mut port, &sim, &[1, 2])),
                Err(expected)
            );
            assert_eq!(edges, [true, false]);
            assert_eq!(bus.bus.messages.len(), usize::from(fail.is_none()));
            if failed_release {
                assert_eq!(sel.state(), State::Busy);
                sim.run(sel.release(&sim, DRIVE)).unwrap();
            }
            assert_eq!(sel.state(), State::Idle);
        }
    }
    let mut bus = bus();
    let mut sel = Line::new(CONFIG);
    let mut port = sel.port(
        &mut bus,
        |level| if level { Ok(()) } else { Err(Kind::Device) },
    );
    assert_eq!(
        sim.run(DEVICE.write(&mut port, &sim, &[5])),
        Err(Kind::Device)
    );
    assert_eq!(sel.state(), State::Busy);
    assert_eq!(bus.bus.messages, [(3, vec![5])]);
    sim.run(sel.release(&sim, DRIVE)).unwrap();
    assert_eq!(sel.state(), State::Idle);
}

#[derive(Default)]
struct Slow {
    started: Option<hw::Instant>,
    finished: bool,
}
impl Preflight for Slow {
    fn preflight(&mut self, _: Client, _: Word, _: usize) -> Result<(), Kind> {
        Ok(())
    }
}
impl Spi for Slow {
    type Error = Kind;
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        _: Client,
        _: &mut [Transfer<'_>],
    ) -> Result<(), Kind> {
        self.started = Some(h.now());
        hw::wait::delay(h, us(7)).await;
        self.finished = true;
        Ok(())
    }
}

#[test]
fn interrupt_during_setup_data_or_hold() {
    for cut in [1, 6, 13] {
        let sim = world();
        let mut bus = Slow::default();
        let mut sel = Line::new(CONFIG);
        let mut levels = vec![];
        let mut port = sel.port(&mut bus, |v| {
            levels.push(v);
            DRIVE(v)
        });
        assert_eq!(
            sim.run_within(us(cut), DEVICE.write(&mut port, &sim, &[1])),
            None
        );
        assert_eq!(port.set_cs(&sim, DEVICE, false), Err(Kind::Invalid));
        assert_eq!(
            sim.run(DEVICE.write(&mut port, &sim, &[2])),
            Err(Kind::Invalid)
        );
        assert_eq!(sel.state(), State::Busy);
        assert_eq!(levels, [true]);
        assert_eq!(bus.started, (cut >= 5).then_some(hw::Instant::ZERO + us(5)));
        assert_eq!(bus.finished, cut >= 12);
        // The host has quiesced the master. A second interruption during
        // hold must keep the GPIO asserted for the duration of a retry.
        assert_eq!(
            sim.run_within(
                us(1),
                sel.release(&sim, |_| -> Result<(), Kind> { panic!() })
            ),
            None
        );
        assert_eq!(sel.state(), State::Busy);
        let before = sim.now();
        sim.run(sel.release(&sim, |v| {
            levels.push(v);
            DRIVE(v)
        }))
        .unwrap();
        sim.run(sel.release(&sim, |_| -> Result<(), Kind> { panic!() }))
            .unwrap();
        assert_eq!(levels, [true, false]);
        assert_eq!(sim.now() - before, CONFIG.hold);
        assert_eq!(sel.state(), State::Idle);
    }
}

#[test]
fn send_futures() {
    let mut bus = Slow::default();
    let mut sel = Line::new(CONFIG);
    {
        let mut port = sel.port(&mut bus, DRIVE);
        let mut ops = [Transfer::Write(&[1])];
        let f = port.transfer(&NopHal, DEVICE, &mut ops);
        assert_send(&f);
        println!("external_transfer {}", size_of_val(&f));
    }
    let f = sel.release(&NopHal, DRIVE);
    assert_send(&f);
    println!("external_release {}", size_of_val(&f));
}

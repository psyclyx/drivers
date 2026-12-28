//! Playback over both buses, with faults, drops and removal.
use core::{cell::RefCell, future::Future, pin::pin, task::Poll};
use hw::{Kind, NopHal, exec::step, testing::ZeroMmio, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_hv_haptics::{
    Config, Controller, Error, Event, Fault, Invalid, Link, Rate, State, Timeouts, Unsupported,
    link::{LinkState, SENSE_MV, identity},
    wire::{Drive, FIFO},
};
use qcom_hv_haptics_model::{Block, CONFIG, PAGES, Stream, bus};
use qcom_spmi::{Config as ArbConfig, Controller as Arb};
use qcom_spmi_model::{ArbModel, ModelConfig, bus_windows, map_v8, windows};
use sim::{DMA_BASE, FlatRegs, Sim};
use soundwire::{Client, Number};
use soundwire_model::{Model, ModelConfig as LinkConfig, Peripheral};
use spmi_model::{Injection, PauseAfter, TargetBus};
use std::rc::Rc;

type Shared = Rc<RefCell<Block>>;
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn run<F: Future>(s: &Sim<FlatRegs>, f: F) -> F::Output {
    s.run_within(ms(500), f).expect("hung")
}
fn controller(config: Config) -> Controller {
    Controller::new(PAGES, config, Timeouts::LINUX).unwrap()
}
fn ready(s: &Sim<FlatRegs>) -> (TargetBus, Shared, Controller) {
    let (mut b, block) = bus();
    let mut c = controller(CONFIG);
    run(s, c.start(&mut b, s)).unwrap();
    (b, block, c)
}
fn wave(len: usize) -> Vec<i8> {
    (0..len).map(|i| ((i % 251) as u8).cast_signed()).collect()
}
/// Off, nothing left over and no rule broken.
fn quiet(block: &Shared) {
    let block = block.borrow();
    assert_eq!(block.violations, [""; 0]);
    assert!(!block.playing());
    assert_eq!((block.config[0x4b] & 0x10, block.config[0x68]), (0, 0));
}

#[test]
fn constant() {
    let s = sim();
    let (mut b, block, mut c) = ready(&s);
    quiet(&block);
    {
        let block = block.borrow();
        // 1600 mV, 500 mV headroom, 7690 us.
        assert_eq!((block.config[0x48], block.config[0x67]), (32, 30));
        assert_eq!((block.config[0x5c], block.config[0x5d]), (6, 2));
        assert_eq!((block.config[0x50], block.pattern[0xa0]), (1, 0xff));
    }
    run(&s, c.vibrate(&mut b, &s, 200)).unwrap();
    assert_eq!(c.state(), State::Steady);
    {
        let block = block.borrow();
        assert_eq!((block.config[0x4c], block.config[0x67]), (0x89, 10));
        assert_eq!((block.pattern[0x26], block.pattern[0x71]), (200, 0x3f));
    }
    assert_eq!(run(&s, c.interrupt(&mut b, &s, &[])), Ok(Event::None));
    let r = run(&s, c.vibrate(&mut b, &s, 1));
    assert_eq!(r, Err(Invalid::State.into()));
    let before = s.now();
    run(&s, c.halt(&mut b, &s)).unwrap();
    // The brake has three half periods.
    assert!(s.now() - before >= hw::time::us(7692 * 3 / 2));
    quiet(&block);
    assert_eq!(block.borrow().enables, 1);
    run(&s, c.halt(&mut b, &s)).unwrap();
    run(&s, c.stop(&mut b, &s)).unwrap();
    assert_eq!(block.borrow().config[0x46], 0);
    let r = run(&s, c.halt(&mut b, &s));
    assert_eq!(r, Err(Invalid::State.into()));
    run(&s, c.start(&mut b, &s)).unwrap();
    // Another user holds the boost converter on.
    block.borrow_mut().boost[0x46] = 0x80;
    run(&s, c.vibrate(&mut b, &s, 200)).unwrap();
    assert_eq!(block.borrow().config[0x68], 3);
    run(&s, c.halt(&mut b, &s)).unwrap();
    quiet(&block);
}
#[test]
fn waveforms() {
    let s = sim();
    let (mut b, block, mut c) = ready(&s);
    for (len, take) in [
        (1, 1),
        (3, 8),
        (320, 100),
        (323, 64),
        (9001, 700),
        (20_002, 8000),
    ] {
        let wave = wave(len);
        block.borrow_mut().played.clear();
        run(&s, c.play(&mut b, &s, 3600, Rate::Khz24, &wave)).unwrap();
        let r = run(&s, c.interrupt(&mut b, &s, &wave[1..]));
        assert_eq!(r, Err(Invalid::Samples.into()));
        let mut done = false;
        for _ in 0..100 {
            block.borrow_mut().consume(take);
            match run(&s, c.interrupt(&mut b, &s, &wave)).unwrap() {
                Event::Done => {
                    done = true;
                    break;
                }
                Event::None => assert!(!block.borrow().pending()),
                Event::Playing => {}
            }
        }
        assert!(done, "len={len}");
        assert_eq!(block.borrow().played, wave);
        quiet(&block);
        assert_eq!(c.state(), State::Ready);
        assert_eq!(block.borrow().pattern[0x24], 0);
    }
    let r = run(&s, c.play(&mut b, &s, 3600, Rate::Khz8, &[]));
    assert_eq!(r, Err(Invalid::Samples.into()));
    // An early end leaves samples that the next waveform must not play.
    run(&s, c.play(&mut b, &s, 3600, Rate::Khz8, &wave(300))).unwrap();
    run(&s, c.halt(&mut b, &s)).unwrap();
    block.borrow_mut().played.clear();
    run(&s, c.play(&mut b, &s, 3600, Rate::Resonance, &[5; 4])).unwrap();
    block.borrow_mut().consume(400);
    assert_eq!(block.borrow().played, [5; 4]);
}
#[test]
fn voltages() {
    let s = sim();
    let (mut b, block, mut c) = ready(&s);
    let r = run(&s, c.play(&mut b, &s, 10_001, Rate::Khz8, &[1]));
    assert_eq!(r, Err(Invalid::Voltage(10_001).into()));
    run(&s, c.play(&mut b, &s, 10_000, Rate::Khz8, &[1])).unwrap();
    assert_eq!(
        (block.borrow().config[0x48], block.borrow().config[0x67]),
        (200, 20)
    );
    run(&s, c.stop(&mut b, &s)).unwrap();
    // The charger clamps the boost converter and owns the handshake.
    block.borrow_mut().boost[0x70] = 1;
    block.borrow_mut().boost[0x46] = 0x80;
    run(&s, c.start(&mut b, &s)).unwrap();
    run(&s, c.play(&mut b, &s, 8300, Rate::Khz8, &[1])).unwrap();
    assert_eq!(
        (block.borrow().config[0x48], block.borrow().config[0x68]),
        (100, 0)
    );
    run(&s, c.stop(&mut b, &s)).unwrap();
    // The low-voltage stage has other steps.
    block.borrow_mut().config[0x0d] = 0;
    assert_eq!(run(&s, c.start(&mut b, &s)).unwrap().max_mv, 6000);
    assert_eq!(block.borrow().config[0x48], 50);
    let r = run(&s, c.play(&mut b, &s, 6050, Rate::Khz8, &[1]));
    assert_eq!(r, Err(Invalid::Voltage(6050).into()));
    for (mv, ohm, headroom) in [
        (4500, 15, 500),
        (4501, 15, 1000),
        (3500, 14, 500),
        (3501, 14, 1000),
        (7000, 14, 1000),
        (7001, 14, 1500),
    ] {
        assert_eq!(Drive::new(mv, ohm).headroom_mv, headroom, "{mv} {ohm}");
    }
    assert_eq!(Drive::new(10_000, 8).mv, 9500);
    for (config, want) in [
        (
            Config {
                period_us: 0,
                ..CONFIG
            },
            Invalid::Period(0),
        ),
        (
            Config {
                period_us: 20_476,
                ..CONFIG
            },
            Invalid::Period(20_476),
        ),
        (
            Config {
                threshold: 63,
                ..CONFIG
            },
            Invalid::Threshold(63),
        ),
        (
            Config {
                threshold: 4096,
                ..CONFIG
            },
            Invalid::Threshold(4096),
        ),
    ] {
        let r = Controller::new(PAGES, config, Timeouts::LINUX);
        assert_eq!(r.err(), Some(want.into()));
    }
}
#[test]
fn faults() {
    let s = sim();
    for (fault, want) in [
        (Injection::Ignore(0x48), Error::from(Fault::Latch(0x48))),
        (Injection::Ignore(0x4c), Fault::Latch(0x4c).into()),
        (
            Injection::Read(0x0b, Kind::Device),
            Fault::Bus(Kind::Device).into(),
        ),
        (
            Injection::Write(0x66, Kind::Timeout),
            Fault::Bus(Kind::Timeout).into(),
        ),
    ] {
        let (mut b, block, mut c) = ready(&s);
        block.borrow_mut().config.inject(fault);
        let r = run(&s, c.play(&mut b, &s, 3600, Rate::Khz8, &[1; 9]));
        assert_eq!(r, Err(want));
        assert_eq!(c.state(), State::Changing);
        let r = run(&s, c.play(&mut b, &s, 3600, Rate::Khz8, &[1; 9]));
        assert_eq!(r, Err(Invalid::State.into()));
        run(&s, c.halt(&mut b, &s)).unwrap();
        quiet(&block);
        run(&s, c.play(&mut b, &s, 3600, Rate::Khz8, &[1; 9])).unwrap();
    }
    // The supply does not settle. A restart turns the block off and on.
    let (mut b, block, mut c) = ready(&s);
    block.borrow_mut().stuck = true;
    let r = run(&s, c.vibrate(&mut b, &s, 9));
    assert!(matches!(r, Err(Error::Timeout { .. })));
    run(&s, c.stop(&mut b, &s)).unwrap();
    run(&s, c.start(&mut b, &s)).unwrap();
    // It does not go off after play, which toggles the block.
    run(&s, c.vibrate(&mut b, &s, 9)).unwrap();
    block.borrow_mut().stuck = true;
    let enables = block.borrow().enables;
    run(&s, c.halt(&mut b, &s)).unwrap();
    assert_eq!(block.borrow().enables, enables + 1);
    quiet(&block);
    // Other revisions are refused before any write.
    let (mut b, block) = bus();
    block.borrow_mut().pattern[1] = 4;
    let r = run(&s, controller(CONFIG).start(&mut b, &s));
    assert_eq!(r, Err(Unsupported::Revision(0x500, 0x400).into()));
    assert!(b.log.iter().all(|entry| !entry.2));
}
/// Drop each call after each transfer. `stop` always ends the play and
/// `start` works again.
#[test]
fn cancellation() {
    let s = sim();
    let mut calls = [0; 5];
    let long = wave(400);
    for (kind, calls) in calls.iter_mut().enumerate() {
        for nth in 1..1000 {
            let (mut b, block, mut c) = ready(&s);
            match kind {
                2 => {
                    run(&s, c.play(&mut b, &s, 3600, Rate::Khz8, &long)).unwrap();
                    block.borrow_mut().consume(300);
                }
                3 => run(&s, c.vibrate(&mut b, &s, 9)).unwrap(),
                _ => {}
            }
            let mut paused = PauseAfter::new(b, nth);
            let finished = {
                let bus = &mut paused;
                let done = s.run_within(ms(200), async {
                    match kind {
                        0 => c.vibrate(bus, &s, 9).await,
                        1 => c.play(bus, &s, 3600, Rate::Khz8, &long).await,
                        2 => c.interrupt(bus, &s, &long).await.map(|_| ()),
                        3 => c.halt(bus, &s).await,
                        _ => c.open_link(bus, &s).await,
                    }
                });
                done.inspect(|r| assert_eq!(*r, Ok(()))).is_some()
            };
            let mut b = paused.into_inner();
            if finished {
                *calls = nth - 1;
                break;
            }
            run(&s, c.stop(&mut b, &s)).unwrap();
            quiet(&block);
            assert_eq!(block.borrow().config[0x46], 0);
            run(&s, c.start(&mut b, &s)).unwrap();
            assert_eq!(c.state(), State::Ready);
        }
    }
    println!("transfers {calls:?}");
    assert!(calls.iter().all(|&n| n > 9));
}
fn walk(plan: &Removal) -> (Sim<ArbModel>, Shared, Result<(), Error>) {
    let mut dev = ArbModel::new(ModelConfig {
        version: 0x8000_0000,
        ee: 0,
    })
    .with_counts([8, 8, 0, 0]);
    for (apid, page) in (8..).zip([PAGES.config, PAGES.pattern, PAGES.boost]) {
        dev.assign(apid, page, 0, true);
    }
    let (secondary, block) = bus();
    dev.secondary = secondary;
    let s = Sim::new(dev, DMA_BASE);
    let regs = Faulty::new(s.mmio(), plan);
    let wave = wave(340);
    let r = s
        .run_within(ms(5000), async {
            let mut arb: Arb<_, 16> =
                Arb::with_capacity(bus_windows(&regs, 1), ArbConfig::canoe(1));
            arb.start(&s).map_err(|e| {
                assert_eq!(e, qcom_spmi::Error::Gone);
                Error::Gone
            })?;
            let mut c = controller(CONFIG);
            c.start(&mut arb, &s).await?;
            c.vibrate(&mut arb, &s, 9).await?;
            c.halt(&mut arb, &s).await?;
            c.play(&mut arb, &s, 3600, Rate::Khz8, &wave).await?;
            for _ in 0..2 {
                block.borrow_mut().consume(400);
                c.interrupt(&mut arb, &s, &wave).await?;
            }
            assert_eq!(c.state(), State::Ready);
            c.open_link(&mut arb, &s).await?;
            c.stop(&mut arb, &s).await
        })
        .expect("hung");
    (s, block, r)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, block, r) = walk(&plan);
    r.unwrap();
    quiet(&block);
    assert_eq!(block.borrow().played, wave(340));
    let trace = s.records();
    assert_eq!(audit::fences(&trace, map_v8()).count(), 0);
    assert_eq!(audit::sync(&trace, map_v8()).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let removal = Removal::after(k);
        match walk(&removal).2 {
            Ok(()) => assert_eq!(removal.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}
fn link(cfg: LinkConfig) -> (Model<Stream>, Number) {
    let number = Number::new(3).unwrap();
    let mut b = Model::new(cfg);
    b.attach(Peripheral::new(
        number,
        identity().unwrap(),
        Stream::default(),
    ));
    (b, number)
}
async fn stream(b: &mut Model<Stream>, c: &mut Link, s: &Sim<FlatRegs>) -> Result<(), Error> {
    assert_eq!(c.prepare(b, s, 5000, true).await?, (SENSE_MV / 50) as u8);
    c.start(b, s).await?;
    c.stop(b, s).await
}
#[test]
fn soundwire() {
    let s = sim();
    let id = identity().unwrap();
    // Qualcomm, as `reg = <0x03 0xf0170220>` in the device tree.
    assert_eq!((id.manufacturer, id.part, id.unique), (0x0217, 0xf003, 0));
    assert_eq!(id.raw().unwrap().swap_bytes() >> 16, 0x0003_f017_0220);
    let (mut b, number) = link(LinkConfig::default());
    let mut c = Link::new(Client(number));
    let r = run(&s, c.prepare(&mut b, &s, 10_001, false));
    assert_eq!(r, Err(Invalid::Voltage(10_001).into()));
    assert_eq!(run(&s, c.start(&mut b, &s)), Err(Invalid::State.into()));
    run(&s, c.stop(&mut b, &s)).unwrap();
    assert_eq!(b.commands.len(), 0);
    assert_eq!(run(&s, c.prepare(&mut b, &s, 5000, false)), Ok(100));
    run(&s, c.start(&mut b, &s)).unwrap();
    assert_eq!(c.state(), LinkState::Playing);
    let target = &b.devices[&number].target;
    assert_eq!((target.vmax, target.play, target.gain), (100, 0x84, 0));
    run(&s, c.stop(&mut b, &s)).unwrap();
    assert_eq!(b.devices[&number].target.play, 4);
    run(&s, stream(&mut b, &mut c, &s)).unwrap();
    assert_eq!(b.devices[&number].target.gain, 0x14);
    // Fail and remove at each command.
    let (mut b, number) = link(LinkConfig::default());
    let mut c = Link::new(Client(number));
    run(&s, stream(&mut b, &mut c, &s)).unwrap();
    let total = b.commands.len();
    assert_eq!(total, 6);
    for at in 0..total {
        let fault = LinkConfig {
            fault: Some(at),
            remove: None,
        };
        let (mut b, number) = link(fault);
        let mut c = Link::new(Client(number));
        let r = run(&s, stream(&mut b, &mut c, &s));
        assert_eq!(r, Err(Fault::Bus(Kind::Device).into()));
        assert_eq!(c.state(), LinkState::Changing);
        run(&s, c.stop(&mut b, &s)).unwrap();
        assert_eq!(b.devices[&number].target.play, 4);
        run(&s, stream(&mut b, &mut c, &s)).unwrap();
        let remove = LinkConfig {
            fault: None,
            remove: Some(at),
        };
        let (mut b, number) = link(remove);
        let mut c = Link::new(Client(number));
        let r = run(&s, stream(&mut b, &mut c, &s));
        assert_eq!(r, Err(Error::Gone));
    }
}
#[test]
fn send() {
    let mut b = Arb::new(windows(&ZeroMmio), ArbConfig::HOLI);
    let h = NopHal;
    let mut c = controller(CONFIG);
    let wave = [0; 8];
    let f = c.play(&mut b, &h, 0, Rate::Khz8, &wave);
    hw::testing::assert_send(&f);
    println!("play {}", size_of_val(&f));
    drop(f);
    let f = c.interrupt(&mut b, &h, &wave);
    hw::testing::assert_send(&f);
    println!("interrupt {}", size_of_val(&f));
    drop(f);
    // Nothing runs before the first poll.
    let mut f = pin!(c.halt(&mut b, &h));
    assert_eq!(step(f.as_mut()), Poll::Ready(Err(Invalid::State.into())));
}
proptest! {
    /// Any waveform comes out unchanged at any pace of the interrupts.
    #[test]
    fn unchanged(
        wave in proptest::collection::vec(any::<i8>(), 1..12_000),
        paces in proptest::collection::vec(1..=usize::from(FIFO), 1..8),
    ) {
        let s = sim();
        let (mut b, block, mut c) = ready(&s);
        run(&s, c.play(&mut b, &s, 3600, Rate::Khz48, &wave)).unwrap();
        let mut done = false;
        for &pace in paces.iter().cycle().take(30_000) {
            block.borrow_mut().consume(pace);
            if run(&s, c.interrupt(&mut b, &s, &wave)).unwrap() == Event::Done {
                done = true;
                break;
            }
        }
        prop_assert!(done);
        prop_assert_eq!(&block.borrow().played, &wave);
        prop_assert!(block.borrow().violations.is_empty());
    }
}

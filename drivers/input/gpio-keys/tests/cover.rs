//! The magnetic cover sensor of the OnePlus 15 behind its SM8850 pad.
use gpio::{Bias, Trigger, input::Local};
use gpio_keys::{Action, Button, Config, Controller, Error, Event, State, mkh100a};
use hw::time::ms;
use probe::{Faulty, Removal, audit};
use qcom_tlmm::{Controller as Pins, Mode, Pin, Soc, regs::canoe::TLMM_CANOE};
use qcom_tlmm_model::TlmmModel;
use sim::{DMA_BASE, Sim, SimMmio};

const CODE: u16 = 0x10;
type Rig<'a> = (Pins<SimMmio<TlmmModel>>, Controller<Pin, 1>);

fn pad() -> Pin {
    Pin::on(Soc::Canoe, 98).unwrap()
}
fn event(attached: bool) -> [Option<Event>; 1] {
    [Some(Event {
        action: Action::Switch,
        code: CODE,
        value: i32::from(attached),
    })]
}
fn world(attached: bool) -> Sim<TlmmModel> {
    let s = Sim::new(TlmmModel::canoe(), DMA_BASE);
    magnet(&s, attached);
    s
}
fn magnet(s: &Sim<TlmmModel>, attached: bool) {
    s.with_device(|d, _| d.input(pad(), !attached));
}
fn sensor() -> Controller<Pin, 1> {
    let buttons = [Button::mkh100a(pad(), CODE)];
    Controller::new(Config { buttons }).unwrap()
}
/// Bring the pad and the sensor up, and return the first report.
fn rig(s: &Sim<TlmmModel>) -> (Rig<'_>, [Option<Event>; 1]) {
    let mut pins = Pins::on(Soc::Canoe, s.mmio());
    let mut cover = sensor();
    pins.configure(pad(), Mode::Input, Bias::None, 2).unwrap();
    s.advance(mkh100a::SETTLE);
    let first = s
        .run_within(ms(1), cover.start(&mut Local(&mut pins), &mut (), s))
        .expect("hung")
        .unwrap();
    let route = cover.route(0).unwrap();
    assert!(route.enabled && !route.wakeup);
    assert_eq!(route.trigger, Some(Trigger::Both));
    pins.interrupt(pad(), Trigger::Both).unwrap();
    ((pins, cover), first)
}
/// Deliver a pending interrupt, as the summary handler does.
fn interrupt(s: &Sim<TlmmModel>, (pins, cover): &mut Rig<'_>) -> bool {
    let taken = pins.take_irq(pad()).unwrap();
    if taken {
        assert_eq!(cover.on_irq(0, s.now()).unwrap(), [None; 2]);
    }
    taken
}
fn service(s: &Sim<TlmmModel>, (pins, cover): &mut Rig<'_>) -> [Option<Event>; 1] {
    s.run_within(ms(1), cover.service(&mut Local(pins), &mut (), s))
        .expect("hung")
        .unwrap()
}

#[test]
fn position_at_start() {
    let (rig, first) = rig(&world(true));
    assert_eq!(first, event(true));
    assert_eq!(rig.1.pressed(0), Ok(true));
}

#[test]
fn attach_and_remove() {
    let s = world(false);
    let (mut rig, first) = rig(&s);
    // A switch starts off, so there is no change to report.
    assert_eq!(first, [None]);
    assert_eq!(rig.1.pressed(0), Ok(false));
    assert!(!interrupt(&s, &mut rig));
    for attached in [true, false, true] {
        magnet(&s, attached);
        assert!(interrupt(&s, &mut rig));
        assert_eq!(rig.1.deadline(), Some(s.now() + ms(50)));
        assert!(rig.1.stay_awake());
        s.advance(ms(49));
        assert_eq!(service(&s, &mut rig), [None]);
        s.advance(ms(1));
        assert_eq!(service(&s, &mut rig), event(attached));
        assert_eq!(rig.1.pressed(0), Ok(attached));
        assert!(!rig.1.stay_awake());
    }
}

#[test]
fn a_cover_that_passes_by_is_not_reported() {
    let s = world(false);
    let (mut rig, _) = rig(&s);
    magnet(&s, true);
    assert!(interrupt(&s, &mut rig));
    s.advance(ms(30));
    magnet(&s, false);
    assert!(interrupt(&s, &mut rig));
    // The last edge counts.
    s.advance(ms(20));
    assert_eq!(service(&s, &mut rig), [None]);
    assert!(rig.1.stay_awake());
    s.advance(ms(30));
    assert_eq!(service(&s, &mut rig), [None]);
    assert_eq!(rig.1.deadline(), None);
    assert_eq!(rig.1.pressed(0), Ok(false));
}

#[test]
fn attached_during_suspend() {
    let s = world(false);
    let (mut rig, _) = rig(&s);
    rig.1.suspend(&s).unwrap();
    let route = rig.1.route(0).unwrap();
    assert!(route.enabled && route.wakeup);
    assert_eq!(route.trigger, Some(Trigger::Both));
    // Awake or not, this pad reaches the PDC through its gate.
    assert!(pad().pdc().is_some());
    rig.0.wake_checked(pad(), true).unwrap();
    magnet(&s, true);
    assert_eq!(s.with_device(|d, _| d.pdc_input(pad())), Some(false));
    assert!(interrupt(&s, &mut rig));
    // A switch is not simulated like a key: the sample decides.
    assert!(rig.1.stay_awake());
    let (pins, cover) = &mut rig;
    let changes = s
        .run_within(ms(1), cover.resume(&mut Local(pins), &mut (), &s))
        .expect("hung")
        .unwrap();
    assert_eq!(changes, event(true));
    assert_eq!(cover.state(), State::Running);
    pins.wake_checked(pad(), false).unwrap();
}

#[test]
fn masked_and_sampled_again() {
    let s = world(true);
    let (mut rig, _) = rig(&s);
    assert_eq!(
        rig.1.enable(0, false, s.now()).unwrap(),
        event(false)[0],
        "a masked switch reads as off"
    );
    assert!(!rig.1.route(0).unwrap().enabled);
    rig.0.mask(pad()).unwrap();
    assert_eq!(rig.1.enable(0, true, s.now()), Ok(None));
    rig.0.interrupt(pad(), Trigger::Both).unwrap();
    s.advance(mkh100a::DEBOUNCE);
    assert_eq!(service(&s, &mut rig), event(true));
}

fn gone(e: qcom_tlmm::Error) -> Error {
    assert_eq!(e, qcom_tlmm::Error::Gone);
    Error::Gone
}
fn life(plan: &Removal) -> (Sim<TlmmModel>, Result<(), Error>) {
    let s = world(true);
    let mut pins = Pins::on(Soc::Canoe, Faulty::new(s.mmio(), plan));
    let run = async {
        let mut cover = sensor();
        pins.configure(pad(), Mode::Input, Bias::None, 2)
            .map_err(gone)?;
        s.sleep(mkh100a::SETTLE).await;
        let first = cover.start(&mut Local(&mut pins), &mut (), &s).await?;
        assert_eq!(first, event(true));
        pins.interrupt(pad(), Trigger::Both).map_err(gone)?;
        magnet(&s, false);
        assert!(pins.take_irq(pad()).map_err(gone)?);
        cover.on_irq(0, s.now())?;
        s.sleep(mkh100a::DEBOUNCE).await;
        let change = cover.service(&mut Local(&mut pins), &mut (), &s).await?;
        assert_eq!(change, event(false));
        cover.suspend(&s)?;
        pins.wake_checked(pad(), true).map_err(gone)?;
        magnet(&s, true);
        let change = cover.resume(&mut Local(&mut pins), &mut (), &s).await?;
        assert_eq!(change, event(true));
        pins.mask(pad()).map_err(gone)?;
        assert_eq!(cover.stop(&s), event(false));
        Ok(())
    };
    let result = s.run_within(ms(1000), run).expect("hung");
    (s, result)
}
#[test]
fn audit_and_removal() {
    let plan = Removal::after(u64::MAX);
    let (s, result) = life(&plan);
    result.unwrap();
    let trace = s.records();
    assert_eq!(audit::fences(&trace, TLMM_CANOE).count(), 0);
    assert_eq!(audit::sync(&trace, TLMM_CANOE).count(), 0);
    println!("{} accesses", plan.accesses());
    for k in 0..=plan.accesses() {
        let plan = Removal::after(k);
        match life(&plan).1 {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "k={k}"),
            Err(e) => assert_eq!(e, Error::Gone, "k={k}"),
        }
    }
}

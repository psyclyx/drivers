//! Panel sequences on the ideal bus, including page restore after a failure.
use dsi_model::{CHANNEL, CLIENT};
use hw::time::ms;
use mdss_panel::{Cabc, Controller, Error, Fault, Invalid, Set, State, Unsupported};
use mdss_panel_model::{Chip, Glass, Reset, batch, bus, config, hs, lp};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
const LINE: gpio::Line<()> = gpio::Line {
    pin: (),
    active_low: true,
};
#[test]
fn power() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Nt36672c);
    let mut reset = Reset::default();
    let cfg = config();
    let mut c = Controller::new(&cfg).unwrap();
    assert_eq!(
        s.run(c.enable(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.reset(&mut reset, LINE, &s)).unwrap();
    assert_eq!(reset.levels, [false, true]);
    s.run(c.enable(&mut b, &s)).unwrap();
    s.run(c.post_enable(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(c.brightness(&mut b, &s, 42)),
        Err(Error::Unsupported(Unsupported::External))
    );
    let t = s.now();
    s.run(c.prepare_light(&s)).unwrap();
    s.run(c.prepare_light(&s)).unwrap();
    assert_eq!(s.now().since(t), ms(6));
    s.run(c.cabc(&mut b, &s, Cabc::Ui)).unwrap();
    assert_eq!(c.mode(), Some(Cabc::Ui));
    assert_eq!(b.target::<Glass>(CHANNEL).unwrap().cabc, 1);
    s.run(c.check(&mut b, &s)).unwrap();
    assert!(b.log.last().unwrap().flags.ack);
    s.run(c.disable(&mut b, &s)).unwrap();
    assert!(b.target::<Glass>(CHANNEL).unwrap().panel.sleeping);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn page_restoration() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Ili7807s);
    let mut cfg = config();
    cfg.read_on = hs(&[0x39, 1, 0, 0, 2, 0, 4, 255, 0x78, 7, 0]);
    cfg.read_off = hs(&[0x39, 1, 0, 0, 0, 0, 4, 255, 0x78, 7, 15]);
    let mut c = Controller::new(&cfg).unwrap();
    c.handoff(&s);
    b.target::<Glass>(CHANNEL).unwrap().page = 15;
    assert_eq!(
        s.run(c.check(&mut b, &s)),
        Err(Error::Device(Fault::Status(0x80)))
    );
    assert_eq!(b.target::<Glass>(CHANNEL).unwrap().page, 15);
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn faults() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Nt36672c);
    let mut reset = Reset {
        fail: Some(1),
        ..Default::default()
    };
    let cfg = config();
    let mut c = Controller::new(&cfg).unwrap();
    assert_eq!(
        s.run(c.reset(&mut reset, LINE, &s)),
        Err(Error::Device(Fault::Gpio))
    );
    assert_eq!(c.state(), State::Failed);
    c.prepared(&s);
    b.inject(1, hw::Kind::Gone);
    assert_eq!(s.run(c.enable(&mut b, &s)), Err(Error::Gone));
    assert_eq!(b.log.len(), 1);
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn dcs() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Nt36672c);
    let mut cfg = config();
    cfg.dcs_light = Some((CLIENT, 4095));
    let mut c = Controller::new(&cfg).unwrap();
    c.handoff(&s);
    s.run(c.brightness(&mut b, &s, 0x543)).unwrap();
    assert_eq!(b.target::<Glass>(CHANNEL).unwrap().panel.brightness, 0x543);
    assert_eq!(
        s.run(c.brightness(&mut b, &s, 4096)),
        Err(Error::Invalid(Invalid::Level))
    );
}
#[test]
fn bad_tail() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Nt36672c);
    let set = lp(&[5, 1, 0, 0, 10, 0, 1, 17, 5, 1, 0, 0, 0, 0, 2, 41]);
    assert_eq!(
        s.run(set.send(&mut b, &s)),
        Err(Error::Invalid(Invalid::Header))
    );
    assert_eq!(b.log.len(), 0);
    let mut cfg = config();
    cfg.cabc[3] = set;
    assert!(Controller::new(&cfg).is_err());
    assert_eq!(Set::EMPTY.reader(), Err(Error::Invalid(Invalid::Check)));
}
/// Pages stay open across a batch and one program changes the refresh rate.
#[test]
fn batched_programs() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Paged5aa5);
    let mut cfg = config();
    let on = [
        0x39, 0, 0, 0x40, 0, 0, 4, 255, 0x5a, 0xa5, 8, 0x15, 0, 0, 0x40, 0, 0, 2, 0xc8, 0x62, 0x39,
        0, 0, 0, 0, 0, 4, 255, 0x5a, 0xa5, 0, 5, 0, 0, 0, 100, 0, 1, 17, 5, 0, 0, 0, 0, 0, 1, 41,
    ];
    cfg.on = batch(&on);
    cfg.off = batch(&[5, 0, 0, 0, 20, 0, 1, 40, 5, 0, 0, 0, 120, 0, 1, 16]);
    cfg.dcs_light = Some((CLIENT, 0xffe));
    let mut c = Controller::new(&cfg).unwrap();
    c.prepared(&s);
    let program = batch(&[0x15, 0, 0, 0, 0, 0, 2, 0x60, 4]);
    assert_eq!(
        s.go(c.apply(&mut b, &s, program)),
        Err(Error::Invalid(Invalid::State))
    );
    s.go(c.enable(&mut b, &s)).unwrap();
    let last: Vec<_> = b.log.iter().map(|m| m.flags.last).collect();
    assert_eq!(last, [false, false, true, true, true]);
    s.go(c.post_enable(&mut b, &s)).unwrap();
    assert_eq!(
        s.go(c.apply(&mut b, &s, Set::EMPTY)),
        Err(Error::Invalid(Invalid::Empty))
    );
    s.go(c.apply(&mut b, &s, program)).unwrap();
    s.go(c.brightness(&mut b, &s, 0x666)).unwrap();
    let g = b.target::<Glass>(CHANNEL).unwrap();
    assert_eq!(g.vendor, [(8, vec![0xc8, 0x62])]);
    assert_eq!(g.panel.brightness, 0x666);
    // The older meaning rejects the batch flag. The newer one rejects a
    // controller number and the flags for scheduling and unicast.
    assert_eq!(
        lp(&on).validate(),
        Err(Error::Unsupported(Unsupported::Flags(0x40)))
    );
    assert_eq!(
        batch(&[5, 0x40, 0, 0, 0, 0, 1, 17]).validate(),
        Err(Error::Invalid(Invalid::Header))
    );
    for flags in [4, 8, 0x10, 0x80] {
        assert_eq!(
            batch(&[5, 0, 0, flags, 0, 0, 1, 17]).validate(),
            Err(Error::Unsupported(Unsupported::Flags(flags)))
        );
    }
    s.go(c.disable(&mut b, &s)).unwrap();
}
proptest! {
#[test]
fn descriptors(data in prop::collection::vec(any::<u8>(),0..130)){
let set=lp(&data);
if let Ok(Some((cmd,tail)))=set.split(){
prop_assert_eq!(tail.bytes.len()+7+cmd.message.bytes.len(),data.len());
prop_assert!(cmd.message.flags.lp);
}
if let Ok(n)=set.validate(){prop_assert!(n<=data.len()/7);}
}
#[test]
fn length(n in 0..300usize){
let mut b=vec![0x29,1,1,0,42,(n>>8) as u8,n as u8];
b.resize(7+n,0x55);
let (cmd,tail)=hs(&b).split().unwrap().unwrap();
prop_assert_eq!(cmd.message.bytes.len(),n);
prop_assert_eq!(cmd.message.channel.index(),1);
prop_assert_eq!(tail,Set::EMPTY);
}
}
#[test]
fn futures() {
    let cfg = config();
    let h = hw::NopHal;
    let mut b = qcom_dsi::Controller::new(
        hw::testing::ZeroMmio,
        qcom_dsi::Config::new(dsi_model::LINK, 5, 8),
    )
    .unwrap();
    let mut c = Controller::new(&cfg).unwrap();
    {
        let f = c.enable(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("enable {}", size_of_val(&f));
    }
    {
        let f = c.enable_link(&mut b, &h, &dsi_model::LINK);
        hw::testing::assert_send(&f);
        println!("enable_link {}", size_of_val(&f));
    }
    {
        let f = c.cabc(&mut b, &h, Cabc::Video);
        hw::testing::assert_send(&f);
        println!("cabc {}", size_of_val(&f));
    }
    {
        use mdss_panel::backlight::{Curve, Scale};
        let f = c.prepare_level(&h, 100, Curve::identity(200), Scale::FULL);
        hw::testing::assert_send(&f);
        println!("prepare_level {}", size_of_val(&f));
    }
    {
        let f = c.check(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("check {}", size_of_val(&f));
    }
    {
        let f = c.disable(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("disable {}", size_of_val(&f));
    }
}

#[test]
fn close_before_delays_or_end() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus(Chip::Nt36672c);
    let t = s.now();
    let set = lp(&[
        5, 0, 0, 0, 0, 0, 1, 17, 5, 0, 0, 0, 3, 0, 1, 41, 5, 0, 0, 1, 0, 0, 1, 40, 5, 0, 0, 0, 0,
        0, 1, 16,
    ]);
    s.run(set.send(&mut b, &s)).unwrap();
    assert_eq!(s.now().since(t), ms(3));
    assert_eq!(b.log.len(), 4);
    assert!(!b.log[0].flags.last);
    assert!(b.log[1..].iter().all(|m| m.flags.last));
    assert!(b.log[2].flags.ack);
}

#[test]
fn reset_waits_for_cancelled_panel_delays() {
    let cfg = config();
    for off in [false, true] {
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut reset = Reset::default();
        let mut b = bus(Chip::Nt36672c);
        let mut panel = Controller::new(&cfg).unwrap();
        panel.prepared(&s);
        if off {
            s.run(panel.enable(&mut b, &s)).unwrap();
            s.run(panel.post_enable(&mut b, &s)).unwrap();
        }
        let t = s.now();
        if off {
            assert_eq!(s.run_within(ms(2), panel.disable(&mut b, &s)), None);
        } else {
            assert_eq!(s.run_within(ms(1), panel.enable(&mut b, &s)), None);
        }
        let n = b.log.len();
        assert_eq!(s.run_within(ms(1), panel.reset(&mut reset, LINE, &s)), None);
        assert_eq!(reset.levels.len(), 0);
        s.run(panel.reset(&mut reset, LINE, &s)).unwrap();
        assert_eq!(s.now().since(t), ms(if off { 10 } else { 9 }));
        assert_eq!(b.log.len(), n);
        assert_eq!(reset.levels, [false, true]);
        assert_eq!(panel.state(), State::Prepared);
    }
}

/// Every future ends within a minute of virtual time.
trait Bounded {
    fn go<F: Future>(&self, f: F) -> F::Output;
}
impl<D: sim::Device> Bounded for Sim<D> {
    fn go<F: Future>(&self, f: F) -> F::Output {
        self.run_within(core::time::Duration::from_secs(60), f)
            .expect("bounded")
    }
}

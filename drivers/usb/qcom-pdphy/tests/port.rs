//! PHY framing, ownership, signal and timeout tests.
use hw::{error::Kind, time::ms};
use proptest::prelude::*;
use qcom_pdphy::{
    Controller, Error, Fault, Filter, Invalid, Irq, State, Tx, Unsupported, Wait, wire,
};
use qcom_pdphy_model::{CONFIG, PAGE, Phy, SINK, bus, packet};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
use usb_pd::{Completion, Frame, Header, Message, Reset, Revision, Roles, Sop, control};

fn phy(b: &mut TargetBus) -> &mut Phy {
    b.target(PAGE).unwrap()
}
fn setup() -> (Sim<FlatRegs>, TargetBus, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    s.run(c.start(&mut b, &s, SINK, Filter::PORT)).unwrap();
    (s, b, c)
}
#[test]
fn send_and_receive() {
    let (s, mut b, mut c) = setup();
    assert_eq!(phy(&mut b).regs[0x40], 1);
    assert_eq!(phy(&mut b).regs[0x4c], 0x21);
    let frame = packet();
    let tx = Tx::Message(frame);
    for outcome in [Completion::Sent, Completion::Discarded, Completion::Failed] {
        phy(&mut b).outcome = Some(outcome);
        s.run(c.submit(&mut b, &s, tx)).unwrap();
        assert_eq!(
            s.run(c.submit(&mut b, &s, tx)),
            Err(Error::Invalid(Invalid::Busy))
        );
        assert!(c.busy());
        assert_eq!(phy(&mut b).tx.last(), Some(&tx));
        assert_eq!(phy(&mut b).regs[0x42], 29);
        assert_eq!(phy(&mut b).regs[0x44], 0x61);
        assert!(phy(&mut b).receive(frame));
        assert!(!phy(&mut b).receive(frame));
        let irq = phy(&mut b).take_irq();
        assert!(irq.message() && irq.overflow());
        assert_eq!(
            s.run(c.on_irq(&mut b, &s, irq)).unwrap().completion,
            Some(outcome)
        );
        assert!(!c.busy());
        assert_eq!(
            s.run(c.submit(&mut b, &s, tx)),
            Err(Error::Invalid(Invalid::Pending))
        );
        assert_eq!(s.run(c.receive(&mut b, &s)), Ok(Some(frame)));
        assert_eq!(s.run(c.receive(&mut b, &s)), Ok(None));
    }
    assert!(b.log.iter().all(|r| r.3.len() <= 8));
    s.run(c.stop(&mut b, &s)).unwrap();
    assert!(!phy(&mut b).receive(frame));
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn collision_late() {
    let (s, mut b, mut c) = setup();
    let f = packet();
    phy(&mut b).race = Some(f);
    assert_eq!(
        s.run(c.submit(&mut b, &s, Tx::Message(f))),
        Err(Error::Invalid(Invalid::Pending))
    );
    assert_eq!(phy(&mut b).tx, [] as [Tx; 0]);
    assert!(!c.busy());
    assert_eq!(s.run(c.receive(&mut b, &s)), Ok(Some(f)));
}
#[test]
fn cable() {
    let (s, mut b, mut c) = setup();
    let roles = Roles {
        host: true,
        source: true,
        revision: Revision::R3,
    };
    let message = Message::control(Header {
        kind: control::SOFT_RESET,
        id: 0,
        roles: Roles {
            revision: Revision::R3,
            ..SINK
        },
    })
    .unwrap();
    let mut frame = Frame {
        target: Sop::Prime,
        message,
    };
    assert!(!phy(&mut b).receive(frame));
    s.run(c.configure(
        &mut b,
        &s,
        roles,
        Filter {
            cable: true,
            ..Filter::PORT
        },
    ))
    .unwrap();
    assert_eq!(phy(&mut b).regs[0x40], 14);
    assert!(phy(&mut b).receive(frame));
    assert_eq!(s.run(c.receive(&mut b, &s)), Ok(Some(frame)));
    s.run(c.send(&mut b, &s, Tx::Message(frame), || Irq(4)))
        .unwrap();
    assert_eq!(phy(&mut b).regs[0x44], 0x45);
    frame.target = Sop::DoublePrime;
    assert_eq!(
        s.run(c.submit(&mut b, &s, Tx::Message(frame))),
        Err(Error::Unsupported(Unsupported::Target(2)))
    );
}
#[test]
fn rx_faults() {
    let (s, mut b, mut c) = setup();
    for (offset, value) in [(0x48, 0), (0x48, 30), (0x4a, 2), (0x81, 0), (0x80, 0)] {
        assert!(phy(&mut b).receive(packet()));
        phy(&mut b).regs[offset] = value;
        assert!(s.run(c.receive(&mut b, &s)).is_err());
        assert_eq!(phy(&mut b).regs[0x4b], 0);
    }
    assert!(phy(&mut b).receive(packet()));
    phy(&mut b).fault = Some(0x88);
    assert_eq!(
        s.run(c.receive(&mut b, &s)),
        Err(Error::Device(Fault::Bus(Kind::Device)))
    );
    assert_eq!(s.run(c.receive(&mut b, &s)), Ok(Some(packet())));
}
#[test]
fn signals() {
    let (s, mut b, mut c) = setup();
    for reset in [Reset::Cable, Reset::Hard] {
        s.run(c.bist(&mut b, &s, Some(8))).unwrap();
        assert_eq!(phy(&mut b).regs[0x4e], 0x88);
        s.run(c.submit(&mut b, &s, Tx::Signal(reset))).unwrap();
        let irq = phy(&mut b).take_irq();
        let report = s.run(c.on_irq(&mut b, &s, irq)).unwrap();
        assert_eq!(report.completion, Some(Completion::Sent));
        assert_eq!(report.hard_reset, reset == Reset::Hard);
        assert_eq!(phy(&mut b).regs[0x4e], 0);
        assert_eq!(phy(&mut b).regs[0x44], 0);
    }
    assert_eq!(c.state(), State::Reset);
    assert!(!phy(&mut b).receive(packet()));
    s.run(c.configure(&mut b, &s, SINK, Filter::PORT)).unwrap();
    s.run(c.submit(&mut b, &s, Tx::Message(packet()))).unwrap();
    phy(&mut b).reset();
    let irq = phy(&mut b).take_irq();
    let report = s.run(c.on_irq(&mut b, &s, irq)).unwrap();
    assert_eq!(report.completion, Some(Completion::Discarded));
    assert!(report.hard_reset);
    assert!(!c.busy());
}
#[test]
fn timeout() {
    let (s, mut b, mut c) = setup();
    let tx = Tx::Message(packet());
    let mut calls = [Irq(4), Irq(0x80)];
    let mut iter = calls.iter_mut().rev();
    let report = s
        .run(c.send(&mut b, &s, tx, || *iter.next().unwrap()))
        .unwrap();
    assert!(report.irq.fast_swap());
    for (tx, wait) in [
        (tx, Wait::Transmit),
        (Tx::Signal(Reset::Hard), Wait::Signal),
    ] {
        let r = s
            .run_within(ms(20), c.send(&mut b, &s, tx, || Irq(0)))
            .unwrap();
        assert!(matches!(r,Err(Error::Timeout{waiting_for,..}) if waiting_for==wait));
        assert_eq!(c.state(), State::Failed);
        assert!(!c.busy());
        assert_eq!(phy(&mut b).regs[0x44], 0);
        s.run(c.start(&mut b, &s, SINK, Filter::PORT)).unwrap();
    }
}
#[test]
fn futures() {
    let mut b = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let hal = hw::NopHal::new();
    let mut c = Controller::new(CONFIG);
    let tx = Tx::Message(packet());
    {
        let f = c.start(&mut b, &hal, SINK, Filter::PORT);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.submit(&mut b, &hal, tx);
        hw::testing::assert_send(&f);
        println!("submit {}", size_of_val(&f));
    }
    {
        let f = c.send(&mut b, &hal, tx, || Irq(4));
        hw::testing::assert_send(&f);
        println!("send {}", size_of_val(&f));
    }
    {
        let f = c.receive(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("receive {}", size_of_val(&f));
    }
    {
        let f = c.on_irq(&mut b, &hal, Irq(2));
        hw::testing::assert_send(&f);
        println!("on_irq {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn fields(host:bool,source:bool,r3:bool,cable:bool,id in 0u8..8){
        let roles=Roles{host,source,revision:if r3{Revision::R3}else{Revision::R2}};
        prop_assert_eq!(wire::config(roles),u8::from(host)*8+u8::from(source)*4+1+u8::from(r3));
        let message=Message::control(Header{kind:control::WAIT,id,roles}).unwrap();
        let target=if cable{Sop::Prime}else{Sop::Partner};
        prop_assert_eq!(Tx::Message(Frame{target,message}).control(),Ok(1+4*u8::from(cable)+if r3{64}else{96}));
    }
}

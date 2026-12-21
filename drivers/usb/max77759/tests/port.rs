//! TCPCI register, interrupt and port sequencing tests.
use hw::time::ms;
use i2c_model::SimI2c;
use max77759::{
    Alarm, Bc, Cc, Controller, DataPath, Error, Invalid, Mode, Orientation, Rp, Sbu, State, Tx,
    Unsupported, Vbus, Wait, pd, wire,
};
use max77759_model::{ADDRESS, CONFIG, Port, ROLES, Target, packet};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use usb_pd::{Completion, Frame, Header, Message, Reset, Revision, Sop, control, typec::Charger};

fn setup() -> (Sim<FlatRegs>, SimI2c, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(Port::default().bus());
    let mut c = Controller::new(CONFIG);
    assert!(s.run(c.start(&mut b, &s)).unwrap().max77779());
    (s, b, c)
}
fn port(b: &mut SimI2c) -> &mut Port {
    &mut b.bus.target_mut::<Target>(ADDRESS).unwrap().device
}

#[test]
fn revisions() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut c = Controller::new(CONFIG);
    for (pid, rev, crossbar, extended) in [
        (0x59, 1, false, false),
        (0x59, 2, false, true),
        (0x79, 1, true, true),
    ] {
        let mut b = SimI2c::new(Port::new(pid, rev).bus());
        port(&mut b).ready = Some(3);
        let id = s.run(c.start(&mut b, &s)).unwrap();
        assert_eq!(id.max77779(), crossbar);
        assert_eq!(id.extended_power(), extended);
        assert_eq!(s.run(c.fast_swap(&mut b, &s, true)).is_ok(), extended);
        for (line, bits) in [(Orientation::Cc1, 0x80), (Orientation::Cc2, 0xc0)] {
            s.run(c.sbu(&mut b, &s, Sbu::DisplayPort(line))).unwrap();
            assert_eq!(port(&mut b).regs[0x94], if crossbar { bits } else { 9 });
        }
        s.run(c.stop(&mut b, &s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(port(&mut b).word(0x12), 0);
        assert_eq!(port(&mut b).regs[0x1a], 15);
    }
    let mut b = SimI2c::new(Port::new(0xdd, 1).bus());
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Unsupported(Unsupported::Product(0xdd)))
    );
    assert_eq!(port(&mut b).writes, []);
    port(&mut b).ready = None;
    let r = s.run_within(ms(2200), c.start(&mut b, &s)).unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn terminations() {
    let (s, mut b, mut c) = setup();
    s.run(c.role(
        &mut b,
        &s,
        Mode::Dual {
            rp: Rp::A3,
            source_first: false,
        },
    ))
    .unwrap();
    assert_eq!(port(&mut b).regs[0x1a], 0x6a);
    assert!(s.run(c.status(&mut b, &s)).unwrap().toggling);
    assert!(s.run(c.orient(&mut b, &s, Orientation::Cc2)).is_err());
    assert!(s.run(c.vconn(&mut b, &s, true)).is_err());
    port(&mut b).regs[0x1d] = 9;
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert_eq!((status.cc1, status.cc2), (Cc::Ra, Cc::Rd));
    s.run(c.orient(&mut b, &s, Orientation::Cc2)).unwrap();
    assert_eq!(port(&mut b).regs[0x1a], 0x27);
    assert_eq!(port(&mut b).regs[0x19] & 1, 1);
    s.run(c.vconn(&mut b, &s, true)).unwrap();
    assert!(s.run(c.status(&mut b, &s)).unwrap().vconn());
    assert_eq!(
        s.run(c.role(&mut b, &s, Mode::Open)),
        Err(Error::Invalid(Invalid::Vconn))
    );
    s.run(c.vconn(&mut b, &s, false)).unwrap();
    s.run(c.role(&mut b, &s, Mode::Sink)).unwrap();
    port(&mut b).regs[0x1d] = 3;
    assert_eq!(s.run(c.status(&mut b, &s)).unwrap().cc1, Cc::Rp(Rp::A3));
    s.run(c.orient(&mut b, &s, Orientation::Cc1)).unwrap();
    assert_eq!(port(&mut b).regs[0x1a], 14);
}
#[test]
fn supplies() {
    let (s, mut b, mut c) = setup();
    assert!(s.run(c.status(&mut b, &s)).unwrap().safe0v);
    s.run(c.vbus(&mut b, &s, Vbus::Sink)).unwrap();
    assert!(s.run(c.status(&mut b, &s)).unwrap().sinking());
    s.run(c.vbus(&mut b, &s, Vbus::Source)).unwrap();
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert!(status.sourcing() && !status.sinking());
    assert!(s.run(c.force_discharge(&mut b, &s, true)).is_err());
    s.run(c.vbus(&mut b, &s, Vbus::Off)).unwrap();
    s.run(c.force_discharge(&mut b, &s, true)).unwrap();
    assert!(s.run(c.vbus(&mut b, &s, Vbus::Source)).is_err());
    assert!(s.run(c.boost(&mut b, &s, true)).is_err());
    s.run(c.force_discharge(&mut b, &s, false)).unwrap();
    s.run(c.discharge(&mut b, &s, 3500, true)).unwrap();
    assert_eq!(port(&mut b).word(0x72), 140);
    s.run(c.alarm(&mut b, &s, Some(Alarm::High(4500)))).unwrap();
    port(&mut b).vbus(5000);
    assert!(b.bus.any_irq());
    let event = s.run(c.take_irq(&mut b, &s)).unwrap();
    assert!(event.alarm() && event.power());
    assert!(!b.bus.any_irq());
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert_eq!(status.mv, 5000);
    assert!(status.present());
    s.run(c.alarm(&mut b, &s, Some(Alarm::Low(3750)))).unwrap();
    port(&mut b).vbus(3200);
    let event = s.run(c.take_irq(&mut b, &s)).unwrap();
    assert!(event.alarm() && event.disconnect());
    let n = port(&mut b).writes.len();
    assert!(s.run(c.alarm(&mut b, &s, Some(Alarm::High(9001)))).is_err());
    assert_eq!(n, port(&mut b).writes.len());
}
#[test]
fn vendor() {
    let (s, mut b, mut c) = setup();
    s.run(c.data_path(&mut b, &s, DataPath::Detect)).unwrap();
    let dev = port(&mut b);
    dev.regs[0x87] = 4;
    dev.regs[0x21] = 1;
    dev.regs[0x1f] = 0x88;
    dev.set(0x80, 0x132);
    dev.alert(0xc200);
    let irq = s.run(c.take_irq(&mut b, &s)).unwrap();
    assert_eq!((irq.fault, irq.vendor), (0x88, 0x132));
    assert!(irq.fast_swap() && irq.bc.unwrap().timeout());
    assert_eq!(port(&mut b).word(0x80), 0);
    assert_eq!(port(&mut b).regs[0x21], 0);
    assert_eq!(port(&mut b).regs[0x1f], 0);
    s.run(c.retry_bc(&mut b, &s)).unwrap();
    for (bits, ty) in [(1, Charger::Sdp), (2, Charger::Cdp), (3, Charger::Dcp)] {
        port(&mut b).regs[0x87] = bits;
        assert_eq!(s.run(c.bc(&mut b, &s)).unwrap().charger(), Some(ty));
    }
    assert_eq!(Bc(0x42).charger(), None);
    s.run(c.data_path(&mut b, &s, DataPath::Usb)).unwrap();
    assert_eq!(port(&mut b).regs[0x8f] & 1, 0);
    assert_eq!(port(&mut b).regs[0x93], 9);
    assert!(s.run(c.retry_bc(&mut b, &s)).is_err());
}
#[test]
fn packet_windows() {
    let (s, mut b, mut c) = setup();
    let f = packet();
    let tx = Tx::Message(f);
    assert!(!port(&mut b).receive(f));
    s.run(c.configure(&mut b, &s, ROLES, 0x23)).unwrap();
    assert_eq!(port(&mut b).regs[0x2e], 4);
    for outcome in [Completion::Sent, Completion::Discarded, Completion::Failed] {
        port(&mut b).outcome = Some(outcome);
        s.run(c.submit(&mut b, &s, tx)).unwrap();
        assert_eq!(
            s.run(c.submit(&mut b, &s, tx)),
            Err(Error::Invalid(Invalid::Busy))
        );
        assert_eq!(port(&mut b).regs[0x51], 30);
        assert_eq!(port(&mut b).regs[0x50], 0x20);
        assert!(port(&mut b).receive(f));
        assert!(!port(&mut b).receive(f));
        assert_eq!(port(&mut b).regs[0x30], 31);
        let event = s.run(c.take_irq(&mut b, &s)).unwrap();
        assert_eq!(event.rx, Some(Ok(f)));
        assert_eq!(event.tx, Some(outcome));
        assert!(event.overflow() && !c.busy());
        assert!(!b.bus.any_irq());
    }
    let f = Frame {
        target: Sop::Prime,
        message: Message::control(Header {
            kind: control::ACCEPT,
            id: 0,
            roles: ROLES,
        })
        .unwrap(),
    };
    assert!(port(&mut b).receive(f));
    assert_eq!(
        s.run(c.submit(&mut b, &s, tx)),
        Err(Error::Invalid(Invalid::Receive))
    );
    assert_eq!(s.run(c.take_irq(&mut b, &s)).unwrap().rx, Some(Ok(f)));
    assert_eq!(port(&mut b).tx, [packet(); 3]);
}
#[test]
fn malformed() {
    let (s, mut b, mut c) = setup();
    s.run(c.configure(&mut b, &s, ROLES, 0x21)).unwrap();
    for (index, value) in [(0x30, 0), (0x30, 32), (0x30, 30), (0x31, 5), (0x33, 0)] {
        assert!(port(&mut b).receive(packet()));
        port(&mut b).regs[index] = value;
        assert!(s.run(c.take_irq(&mut b, &s)).unwrap().rx.unwrap().is_err());
        assert!(!b.bus.any_irq());
    }
    port(&mut b).alert(0x400);
    assert!(s.run(c.take_irq(&mut b, &s)).unwrap().overflow());
    assert!(!b.bus.any_irq());
}
#[test]
fn hard_reset() {
    let (s, mut b, mut c) = setup();
    s.run(c.discharge(&mut b, &s, 3500, true)).unwrap();
    let r = s
        .run(c.send(&mut b, &s, Tx::Signal(Reset::Hard, Revision::R2)))
        .unwrap();
    assert!(r.hard_reset());
    assert_eq!(r.tx, Some(Completion::Sent));
    assert_eq!(port(&mut b).word(0x72), 0);
    assert_eq!(port(&mut b).word(0x12), 0xee7f);
    s.run(c.submit(&mut b, &s, Tx::Message(packet()))).unwrap();
    port(&mut b).alert(8);
    let r = s.run(c.take_irq(&mut b, &s)).unwrap();
    assert!(r.hard_reset());
    assert_eq!(r.tx, Some(Completion::Discarded));
    port(&mut b).outcome = None;
    let r = s
        .run_within(ms(105), c.send(&mut b, &s, Tx::Carrier))
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Transmit,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
    s.run(c.start(&mut b, &s)).unwrap();
    assert!(!c.busy());
}
#[test]
fn futures() {
    let hal = hw::NopHal::new();
    let mut b =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut c = Controller::new(CONFIG);
    {
        let f = c.connector(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("connector {}", size_of_val(&f));
    }
    {
        let f = c.start(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.orient(&mut b, &hal, Orientation::Cc1);
        hw::testing::assert_send(&f);
        println!("orient {}", size_of_val(&f));
    }
    {
        let f = c.send(&mut b, &hal, Tx::Message(packet()));
        hw::testing::assert_send(&f);
        println!("send {}", size_of_val(&f));
    }
    {
        let f = c.take_irq(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("take_irq {}", size_of_val(&f));
    }
    {
        let f = c.rearm_boost(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("rearm_boost {}", size_of_val(&f));
    }
    {
        let f = c.status(&mut b, &hal);
        hw::testing::assert_send(&f);
        println!("status {}", size_of_val(&f));
    }
    {
        use max77759::aux::{Config, Mux};
        let mut aux = Mux::new(Config::internal(1)).unwrap();
        let mut rail = regulator::FixedLevel(1);
        let (mut pins, mut supply) = ((), ());
        let mut binding = aux.bind(&mut pins, &mut rail, &mut supply);
        let f = binding.enable(&mut c, &mut b, &hal, Orientation::Cc1);
        hw::testing::assert_send(&f);
        println!("AUX {}", size_of_val(&f));
    }
}
#[test]
fn resistance() {
    use max77759::{Condition, Watch};
    let (s, mut b, mut c) = setup();
    for product in [0x59, 0x79] {
        *port(&mut b) = Port::new(product, 2);
        s.run(c.start(&mut b, &s)).unwrap();
        port(&mut b).regs[0x85] = 0x22;
        s.run(c.watch(&mut b, &s, Watch::Wet)).unwrap();
        assert_eq!(port(&mut b).regs[0x8e], 0x61);
        let before = port(&mut b).regs;
        let r = s.run(c.connector(&mut b, &s)).unwrap();
        assert_eq!(r.condition(), Condition::Clear);
        assert_eq!(r.cc[0], if product == 0x59 { 6675 } else { 1249 });
        assert_eq!(port(&mut b).regs, before);
        port(&mut b).adc[4] = 10;
        let r = s.run(c.connector(&mut b, &s)).unwrap();
        assert_eq!(r.condition(), Condition::Floating);
        port(&mut b).adc[5] = 12;
        let r = s.run(c.connector(&mut b, &s)).unwrap();
        assert_eq!(r.condition(), Condition::Contaminant);
        port(&mut b).regs[0x85] = 2;
        let r = s.run(c.connector(&mut b, &s)).unwrap();
        assert_eq!(r.condition(), Condition::Sink);
        s.run(c.watch(&mut b, &s, Watch::Dry)).unwrap();
        assert_eq!(port(&mut b).regs[0x8c] & 0x80, 0x80);
        s.run(c.watch(&mut b, &s, Watch::Off)).unwrap();
        port(&mut b).vbus(5000);
        assert_eq!(
            s.run(c.connector(&mut b, &s)),
            Err(Error::Invalid(Invalid::Powered))
        );
    }
}
#[test]
fn interrupted() {
    let (s, mut b, mut c) = setup();
    s.run(c.role(&mut b, &s, Mode::Sink)).unwrap();
    let before = port(&mut b).regs;
    port(&mut b).fail = Some(0x91);
    assert!(s.run(c.connector(&mut b, &s)).is_err());
    assert_eq!(port(&mut b).regs, before);
    assert_eq!(s.run_within(ms(2), c.connector(&mut b, &s)), None);
    assert_eq!(c.state(), State::Measuring);
    assert_eq!(port(&mut b).regs[0x1a], 15);
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(port(&mut b).regs, before);
}
proptest! {
    #[test]
    fn current_source(n:u8){
        prop_assert_eq!(max77759::connector::resistance(true,n),u16::from(n)*49/10);
        prop_assert_eq!(max77759::connector::resistance(false,n),25*(12+u16::from(n)));
    }
    #[test]
    fn disconnect(mv in 3300u16..=21000,pps:bool){
        let v=wire::disconnect(Some(mv),pps,false).unwrap();
        let headroom=if pps{850}else{1250};
        let raw=((u32::from(mv)*19/20)-headroom)*9/250;
        prop_assert_eq!(wire::threshold(v),Ok(raw as u16));
        prop_assert_eq!(wire::disconnect(Some(mv),pps,true),Ok(3500));
    }
    #[test]
    fn cc_levels(level in 0u8..4,sink:bool,second:bool){
        let line=if second{Orientation::Cc2}else{Orientation::Cc1};
        let role=if sink{10}else{5};
        let status=if second{level*4}else{level};
        let expected=if sink{[Cc::Open,Cc::Rp(Rp::Default),Cc::Rp(Rp::A1_5),Cc::Rp(Rp::A3)]}else{[Cc::Open,Cc::Ra,Cc::Rd,Cc::Unknown]};
        prop_assert_eq!(wire::cc(role,status,line),expected[usize::from(level)]);
    }
    #[test]
    fn arbitrary_rx(bytes in prop::collection::vec(any::<u8>(),0..40)){
        if let Ok(f)=pd::decode(&bytes){
            prop_assert_eq!(f.message.bytes(),&bytes[2..]);
            prop_assert_eq!(usize::from(bytes[0])+1,bytes.len());
        }
    }
}

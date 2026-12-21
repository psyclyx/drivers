//! Receiver and transmitter operation over a raw I²C target.
use hw::time::ms;
use i2c_model::SimI2c;
use proptest::prelude::*;
use ra9530::{
    Capacitors, Controller, Error, Events, Fault, Invalid, Mode, Reason, Receiver, State,
    Unsupported, Wait,
    channel::{Kind, header},
    regs::{
        CC_RECEIVED, CC_SENT, CHIP, CHIP_ID, COM, EPP_CAL_STATE, FB_MIN_FREQ, FOD, INT_ENABLE,
        OVSET, SYSTEM_MODE, TX_FOD_THRSH, TX_PING_OCP, TXOCP, VOUT_SET,
    },
    wire,
};
use ra9530_model::{CONFIG, ModelConfig, RECEIVER, Radio, TRANSMITTER};
use sim::{DMA_BASE, FlatRegs, Sim};
fn setup(cfg: ModelConfig) -> (Sim<FlatRegs>, SimI2c, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(Radio::new(cfg).bus()),
        Controller::new(CONFIG).unwrap(),
    )
}
fn dev(b: &mut SimI2c) -> &mut Radio {
    b.bus.target_mut(CONFIG.addr).unwrap()
}
#[test]
fn unknown_identity_and_role_handoff() {
    let (s, mut b, mut c) = setup(ModelConfig {
        id: 0x9412,
        ..ModelConfig::default()
    });
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Unsupported(Unsupported::Id(0x9412)))
    );
    assert_eq!(dev(&mut b).writes, [] as [(u16, u8); 0]);
    dev(&mut b).set(CHIP_ID, CHIP);
    dev(&mut b).reg[SYSTEM_MODE as usize] = 8;
    assert_eq!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Device(Fault::Mode(8)))
    );
    assert_eq!(dev(&mut b).writes, [] as [(u16, u8); 0]);
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(dev(&mut b).reg[SYSTEM_MODE as usize], 0);
}
#[test]
fn epp() {
    let (s, mut b, mut c) = setup(ModelConfig {
        bad_fod: 1,
        ..ModelConfig::default()
    });
    assert_eq!(s.run(c.start(&mut b, &s)).unwrap().otp, (3, 0x22));
    assert_eq!(c.state(), State::Ready);
    let caps = s.run(c.capabilities(&mut b, &s)).unwrap();
    assert_eq!(caps.manufacturer, 0x1234);
    assert_eq!(caps.negotiated_mw, 10_000);
    s.run(c.receive(&mut b, &s, RECEIVER)).unwrap();
    assert_eq!(
        dev(&mut b)
            .writes
            .iter()
            .filter(|(reg, _)| *reg == FOD)
            .count(),
        2
    );
    assert_eq!(dev(&mut b).reg[OVSET as usize], 2);
    assert_eq!(s.run(c.negotiate(&mut b, &s, 16_000)), Ok(15_000));
    s.run(c.output(&mut b, &s, 10_000, 1200)).unwrap();
    let sample = s.run(c.sample(&mut b, &s)).unwrap();
    assert_eq!(sample.output_mv, 10_000);
    assert_eq!(sample.rectified_mv, 9500);
    assert_eq!(sample.frequency_khz, 109);
    assert_eq!(sample.duty_percent, 40);
    assert_eq!(s.run(c.settings(&mut b, &s)), Ok((10_000, 1200)));
    assert_eq!(
        s.run(c.output(&mut b, &s, 10_001, 1200)),
        Err(Error::Invalid(Invalid::Limits))
    );
    assert_eq!(
        s.run(c.output(&mut b, &s, 16_700, 1200)),
        Err(Error::Invalid(Invalid::Limits))
    );
    s.run(c.end_power(&mut b, &s, Reason::Baseline)).unwrap();
    assert_eq!(s.run(c.mode(&mut b, &s)), Ok(Mode::Basic));
    assert_eq!(dev(&mut b).ept, vec![0xf3]);
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(dev(&mut b).word(INT_ENABLE), 0);
}
#[test]
fn baseline() {
    let (s, mut b, mut c) = setup(ModelConfig {
        mode: 1,
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    let cfg = Receiver {
        profile: Mode::Basic,
        output_mv: 5000,
        current_ma: 750,
        ..RECEIVER
    };
    s.run(c.receive(&mut b, &s, cfg)).unwrap();
    s.run(c.charge_status(&mut b, &s, 86)).unwrap();
    assert_eq!(dev(&mut b).sent[0], vec![86]);
    s.run(c.end_power(&mut b, &s, Reason::Full)).unwrap();
    assert_eq!(dev(&mut b).ept, vec![1; 3]);
}
#[test]
fn high_power() {
    let (s, mut b, mut c) = setup(ModelConfig {
        fw: 0x21,
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    dev(&mut b).raise(CC_RECEIVED);
    s.run(c.high_power(&mut b, &s, 23_000, Capacitors::Ab))
        .unwrap();
    assert_eq!(c.state(), State::Ready);
    assert_eq!(s.run(c.mode(&mut b, &s)), Ok(Mode::Proprietary));
    assert_eq!(
        s.run(c.capabilities(&mut b, &s)).unwrap().negotiated_mw,
        23_000
    );
    assert!(s.run(c.pending(&mut b, &s)).unwrap().message());
    let hp = Receiver {
        profile: Mode::Proprietary,
        output_mv: 17_000,
        current_ma: 1250,
        ..RECEIVER
    };
    s.run(c.receive(&mut b, &s, hp)).unwrap();
    assert_eq!(dev(&mut b).reg[OVSET as usize], 6);
    assert_eq!(dev(&mut b).word(VOUT_SET), 1700);
}
#[test]
fn calibration_and_fod() {
    let (s, mut b, mut c) = setup(ModelConfig {
        bad_fod: 3,
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    dev(&mut b).reg[EPP_CAL_STATE as usize] = 0;
    assert_eq!(
        s.run(c.receive(&mut b, &s, RECEIVER)),
        Err(Error::Device(Fault::Calibration))
    );
    dev(&mut b).reg[EPP_CAL_STATE as usize] = 32;
    assert_eq!(
        s.run(c.receive(&mut b, &s, RECEIVER)),
        Err(Error::Device(Fault::Fod))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(!dev(&mut b).writes.iter().any(|(reg, _)| *reg == VOUT_SET));
}
#[test]
fn failure_and_recovery() {
    let (s, mut b, mut c) = setup(ModelConfig {
        stuck: true,
        ..ModelConfig::default()
    });
    assert!(matches!(
        s.run(c.start(&mut b, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        })
    ));
    dev(&mut b).set(COM, 0);
    dev(&mut b).cfg.stuck = false;
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.receive(&mut b, &s, RECEIVER)).unwrap();
    dev(&mut b).cfg.reject_power = true;
    assert_eq!(
        s.run(c.negotiate(&mut b, &s, 15_000)),
        Err(Error::Device(Fault::Negotiation(4)))
    );
    s.run(c.start(&mut b, &s)).unwrap();
    b.vanish();
    assert_eq!(s.run(c.pending(&mut b, &s)), Err(Error::Gone));
}
#[test]
fn tx_and_shutdown() {
    let (s, mut b, mut c) = setup(ModelConfig {
        mode: 0,
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    s.run(c.transmit(&mut b, &s, TRANSMITTER)).unwrap();
    assert_eq!(c.state(), State::Transmitting);
    assert_eq!(dev(&mut b).word(TXOCP), 1400);
    assert_eq!(dev(&mut b).word(TX_FOD_THRSH), 1600);
    assert_eq!(dev(&mut b).word(FB_MIN_FREQ), 499);
    assert!(s.run(c.pending(&mut b, &s)).unwrap().connected());
    s.run(c.charge_status(&mut b, &s, 62)).unwrap();
    assert_eq!(wire::charge_percent(&dev(&mut b).sent[0]), Ok(62));
    dev(&mut b).raise(TX_PING_OCP);
    let events = s.run(c.pending(&mut b, &s)).unwrap();
    assert_eq!(events.faults(), TX_PING_OCP);
    s.run(c.ack(&mut b, &s, events)).unwrap();
    s.run(c.stop(&mut b, &s)).unwrap();
    assert_eq!(dev(&mut b).reg[SYSTEM_MODE as usize], 0);
}
#[test]
fn tx_partial_enable() {
    let (s, mut b, mut c) = setup(ModelConfig {
        mode: 0,
        ..ModelConfig::default()
    });
    s.run(c.start(&mut b, &s)).unwrap();
    dev(&mut b).reject = Some(TXOCP);
    assert!(matches!(
        s.run(c.transmit(&mut b, &s, TRANSMITTER)),
        Err(Error::Device(Fault::Bus(_)))
    ));
    assert_eq!(dev(&mut b).reg[SYSTEM_MODE as usize], 0);
    assert_eq!(c.state(), State::Failed);
    s.run(c.start(&mut b, &s)).unwrap();
    dev(&mut b).cfg.stuck_tx = true;
    assert!(matches!(
        s.run(c.transmit(&mut b, &s, TRANSMITTER)),
        Err(Error::Timeout {
            waiting_for: Wait::Mode,
            ..
        })
    ));
}
#[test]
fn full_channel() {
    let (s, mut b, mut c) = setup(ModelConfig::default());
    s.run(c.start(&mut b, &s)).unwrap();
    let msg: [u8; 1024] = core::array::from_fn(|idx| idx as u8);
    dev(&mut b).message(&msg);
    dev(&mut b).packet(&wire::charge_packet(95).unwrap());
    assert!(b.bus.irq_asserted(CONFIG.addr));
    let flags = s.run(c.pending(&mut b, &s)).unwrap();
    assert!(flags.message() && flags.packet());
    let mut read = [0; 1024];
    assert_eq!(
        s.run(c.message(&mut b, &s, &mut read[..99])),
        Err(Error::Invalid(Invalid::Buffer))
    );
    assert_eq!(s.run(c.message(&mut b, &s, &mut read)), Ok(1024));
    assert_eq!(read, msg);
    let size = s.run(c.packet(&mut b, &s, &mut read)).unwrap();
    assert_eq!(wire::charge_percent(&read[..size]), Ok(95));
    dev(&mut b).raise(CC_SENT);
    s.run(c.ack(&mut b, &s, flags)).unwrap();
    assert!(s.run(c.pending(&mut b, &s)).unwrap().sent());
    s.run(c.send(&mut b, &s, Kind::Authentication, &msg))
        .unwrap();
    assert_eq!(dev(&mut b).sent[0], msg);
    s.run(c.reset_channel(&mut b, &s)).unwrap();
    assert!(!b.bus.irq_asserted(CONFIG.addr));
}
#[test]
fn hostile_lengths() {
    let (s, mut b, mut c) = setup(ModelConfig::default());
    s.run(c.start(&mut b, &s)).unwrap();
    dev(&mut b).message(&[0; 1025]);
    assert_eq!(
        s.run(c.message(&mut b, &s, &mut [0; 1024])),
        Err(Error::Device(Fault::Length(1025)))
    );
    dev(&mut b).packet(&[255]);
    assert_eq!(
        s.run(c.packet(&mut b, &s, &mut [0; 32])),
        Err(Error::Device(Fault::Length(28)))
    );
    assert_eq!(
        s.run(c.send(&mut b, &s, Kind::Data, &[0; 1025])),
        Err(Error::Invalid(Invalid::Buffer))
    );
}
#[test]
fn unsupported_power_and_cancellation() {
    let (s, mut b, mut c) = setup(ModelConfig::default());
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(
        s.run(c.high_power(&mut b, &s, 31_000, Capacitors::All)),
        Err(Error::Device(Fault::Negotiation(60)))
    );
    s.run(c.start(&mut b, &s)).unwrap();
    assert!(
        s.run_within(ms(100), c.high_power(&mut b, &s, 22_000, Capacitors::All))
            .is_none()
    );
    assert_eq!(c.state(), State::Changing);
    assert_eq!(
        s.run(c.settings(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.stop(&mut b, &s)).unwrap();
}
#[test]
fn send_sizes() {
    let h = hw::NopHal::new();
    let mut b =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    {
        let f = c.start(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.receive(&mut b, &h, RECEIVER);
        hw::testing::assert_send(&f);
        println!("rx {}", size_of_val(&f));
    }
    {
        let f = c.transmit(&mut b, &h, TRANSMITTER);
        hw::testing::assert_send(&f);
        println!("tx {}", size_of_val(&f));
    }
    {
        let f = c.high_power(&mut b, &h, 23_000, Capacitors::Ab);
        hw::testing::assert_send(&f);
        println!("power {}", size_of_val(&f));
    }
    {
        let f = c.send(&mut b, &h, Kind::Data, &[1]);
        hw::testing::assert_send(&f);
        println!("message {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut b, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
#[test]
fn header_fields(len in 0usize..2050,percent in 0u8..101){
if let Some(raw)=header(Kind::Data,len){
prop_assert_eq!(raw[0]>>3,0x13);
prop_assert_eq!((u16::from_be_bytes(raw)&0x7ff) as usize,len);
}else{prop_assert!(len==0||len>1024);}
let mut packet=wire::charge_packet(percent).unwrap();
prop_assert_eq!(wire::charge_percent(&packet),Ok(percent));
packet[4]^=1;
prop_assert_eq!(wire::charge_percent(&packet),Err(Error::Device(Fault::Crc)));
}
#[test]
fn bits_and_power(raw in any::<u16>(),code in any::<u8>(),tx in any::<bool>()){
let e=Events{bits:raw,transmitting:tx};
prop_assert_eq!(e.faults(),raw&if tx{0x101e}else{0x1c});
prop_assert_eq!(e.message(),!tx&&raw&0x200!=0);
prop_assert_eq!(wire::power_mw(code),u32::from(code)*500);
prop_assert_eq!(wire::power_code(wire::power_mw(code)),(code>0).then_some(code));
}
}

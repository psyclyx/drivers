//! Command and FIFO behavior.
mod common;
use common::*;
use hw::{
    NopHal,
    testing::{PresetMmio, assert_send},
};
use i2c::{BusError, ErrorKind};
use proptest::prelude::*;
use qcom_geni::{
    Config, Controller, Error, Invalid, Protocol, State, Unsupported, Wait, regs, wire,
};
use qcom_geni_model::{Fault, GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim};
use spi::{Spi, Transfer};

#[test]
fn validation_is_read_only() {
    let s = world(I2C);
    assert!(matches!(
        Controller::new(s.mmio(), fast(Protocol::Spi)),
        Err(Error::Unsupported(Unsupported::Firmware(3)))
    ));
    assert!(matches!(
        Controller::new(s.mmio(), Config::holi(UART, 0)),
        Err(Error::Invalid(Invalid::Clock))
    ));
    let m = GeniModel::new(ModelConfig {
        gsi_only: true,
        ..ModelConfig::new(3)
    });
    let s = Sim::new(m, DMA_BASE);
    assert!(matches!(
        Controller::new(s.mmio(), fast(I2C)),
        Err(Error::Unsupported(Unsupported::Gsi))
    ));
    s.with_device(|m, _| m.vanish());
    assert!(matches!(
        Controller::new(s.mmio(), fast(I2C)),
        Err(Error::Gone)
    ));
}

#[test]
fn uart_partial_reads_ack_and_cancel_fallback() {
    let (s, mut c) = up(UART);
    let irq = c.irq_handle().unwrap();
    c.uart_interrupts(true).unwrap();
    s.with_device(|m, _| m.receive(b"hello!"));
    assert!(s.irq_asserted());
    let snapshot = irq.take_irq().unwrap();
    assert_eq!(snapshot.secondary, 1 << 27);
    c.on_irq(snapshot).unwrap();
    assert!(!s.irq_asserted());
    let mut bytes = [0; 6];
    assert_eq!(c.read_uart(&mut bytes[..2]).unwrap(), 2);
    assert_eq!(c.read_uart(&mut bytes[2..]).unwrap(), 4);
    assert_eq!(&bytes, b"hello!");
    assert!(c.put(42).unwrap());
    s.with_device(|m, _| {
        assert_eq!(m.tx, [42]);
        m.inject(Fault::Cancel);
    });
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert!(s.now() > hw::Instant::ZERO);
    assert_eq!(c.put(22), Err(Error::Invalid(Invalid::State)));
}

#[test]
fn repeated_start_and_recovery() {
    let (s, mut c) = up(I2C);
    let mut buf = [0; 37];
    s.run(EEPROM.write_read(&mut c, &s, &[0x80], &mut buf))
        .unwrap();
    assert_eq!(buf, core::array::from_fn(|i| 128 + i as u8));
    s.with_device(|m, _| {
        assert_eq!(
            m.i2c
                .events()
                .iter()
                .filter(|e| matches!(e, i2c_model::BusEvent::Stop))
                .count(),
            1
        );
        m.inject(Fault::Arbitration);
    });
    let err = s
        .run(EEPROM.write_read(&mut c, &s, &[0], &mut buf))
        .unwrap_err();
    assert_eq!(err.bus_kind(), ErrorKind::ArbitrationLost);
    let bad = i2c::Client::new(i2c::Addr::new(3));
    assert_eq!(
        s.run(bad.write_read(&mut c, &s, &[0], &mut buf))
            .unwrap_err()
            .bus_kind(),
        ErrorKind::NoAck
    );
    s.run(EEPROM.write_read(&mut c, &s, &[7], &mut buf))
        .unwrap();
    assert_eq!(buf[0], 7);
}

#[test]
fn short_command_and_stall_do_not_poison_next_message() {
    let (s, mut c) = up(Protocol::Spi);
    s.with_device(|m, _| m.inject(Fault::Short));
    assert!(matches!(
        s.run(SPI.write(&mut c, &s, &[0; 8])),
        Err(Error::Device(qcom_geni::Fault::Count))
    ));
    s.with_device(|m, _| m.inject(Fault::Stall));
    assert!(matches!(
        s.run(SPI.write(&mut c, &s, &[1])),
        Err(Error::Timeout {
            waiting_for: Wait::Command,
            ..
        })
    ));
    assert_eq!(c.state(), State::Running);
    s.run(SPI.write(&mut c, &s, &[3, 4])).unwrap();
    s.with_device(|m, _| assert_eq!(m.spi.messages, [(0, vec![3, 4])]));
}

proptest! {
    #[test]
    fn full_duplex_spans_fifo(bytes in prop::collection::vec(any::<u8>(),1..256),prefix in prop::collection::vec(any::<u8>(),0..17)){
        let (s,mut c)=up(Protocol::Spi);
        let mut rx=vec![0;bytes.len()];
        s.run(c.transfer(&s,SPI,&mut [Transfer::Write(&prefix),Transfer::Duplex(&bytes,&mut rx)])).unwrap();
        prop_assert_eq!(&rx,&bytes);
        s.with_device(|m,_|assert_eq!(m.spi.messages,[(0,[prefix,bytes].concat())]));
    }
    #[test]
    fn clock_never_exceeds_target(src in 1u32..=u32::MAX,hz in 1u32..=u32::MAX){
        let div=u64::from(src).div_ceil(u64::from(hz));
        prop_assert_eq!(wire::clock(src,hz),(div<=4095).then_some((div as u32)<<4|1));
    }
    #[test]
    fn last_bytes(n in 1u32..=128){
        let status=n.div_ceil(4)|(1<<31)|((n%4)<<28);
        prop_assert_eq!(wire::rx_bytes(status,32),Some(n as usize));
        prop_assert_eq!(wire::rx_bytes(status,((n-1)/4) as u8),None);
    }
}
#[test]
fn send() {
    let m = PresetMmio(&[
        (regs::GENI_FW_REVISION_RO.offset, 0x100),
        (regs::SE_HW_PARAM_0.offset, 0x2010_0000),
        (regs::SE_HW_PARAM_1.offset, 0x2010_0000),
    ]);
    let mut c = Controller::new(m, fast(Protocol::Spi)).unwrap();
    let h = NopHal::new();
    let f = c.start(&h);
    assert_send(&f);
    println!("start {}", size_of_val(&f));
    drop(f);
    let f = SPI.write(&mut c, &h, &[0]);
    assert_send(&f);
    println!("write {}", size_of_val(&f));
    drop(f);
    let f = EEPROM.write_read(&mut c, &h, &[0], &mut []);
    assert_send(&f);
    println!("write_read {}", size_of_val(&f));
}

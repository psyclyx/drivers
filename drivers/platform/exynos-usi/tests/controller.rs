//! USI interfaces and controller failures.
mod common;
use common::*;
use exynos_usi::{Controller, Error, Invalid, State, Wait, regs, wire};
use exynos_usi_model::Fault;
use hw::{
    Mmio, NopHal,
    testing::{ZeroMmio, assert_send},
};
use proptest::prelude::*;
use spi::{Spi, Transfer};

#[test]
fn sysreg_update_preserves_neighbors() {
    let s = world(exynos_usi_model::SPI_CONFIG);
    let mut c = Controller::new(s.mmio(), exynos_usi_model::SPI_CONFIG).unwrap();
    let sys = hw::ArrayMmio::<4>::new();
    sys.write32(4, 0xabcd_1007);
    c.select(&sys, 4).unwrap();
    assert_eq!(sys.read32(4), 0xabcd_1002);
    assert_eq!(c.select(&sys, 3), Err(Error::Invalid(Invalid::Field)));
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.select(&sys, 4), Err(Error::Invalid(Invalid::State)));
}

#[test]
fn trailing_data_and_repeated_start() {
    let (s, mut c) = up(exynos_usi_model::I2C_CONFIG);
    assert_eq!(s.mmio().read(regs::HSI2C_TIMING_FS3), 12 << 16);
    assert_eq!(s.mmio().read(regs::HSI2C_TIMING_FS2), 0xe0);
    let mut bytes = [0; 77];
    let mut msgs = [i2c::Msg::read(EEPROM.addr, &mut bytes)];
    s.with_device(|m, _| m.inject(Fault::Trailing));
    s.run(i2c::I2c::transfer(&mut c, &s, &mut msgs)).unwrap();
    assert_eq!(bytes, core::array::from_fn(|i| i as u8));
    s.run(EEPROM.write_read(&mut c, &s, &[7], &mut bytes))
        .unwrap();
    assert_eq!(bytes[0], 7);
    s.with_device(|m, _| {
        assert_eq!(
            m.i2c
                .events()
                .iter()
                .filter(|e| matches!(e, i2c_model::BusEvent::Stop))
                .count(),
            2
        );
    });
}

#[test]
fn bus_errors_recover() {
    let (s, mut c) = up(exynos_usi_model::I2C_CONFIG);
    let mut buf = [0; 1];
    let absent = i2c::Client::new(i2c::Addr::new(0x51));
    assert_eq!(
        s.run(absent.write_read(&mut c, &s, &[0], &mut buf)),
        Err(Error::Device(exynos_usi::Fault::Nak))
    );
    s.with_device(|m, _| m.inject(Fault::Stall));
    assert!(matches!(
        s.run(EEPROM.write_read(&mut c, &s, &[0], &mut buf)),
        Err(Error::Timeout {
            waiting_for: Wait::I2c,
            ..
        })
    ));
    s.run(EEPROM.write_read(&mut c, &s, &[0x88], &mut buf))
        .unwrap();
    assert_eq!(buf, [0x88]);
}

#[test]
fn spi_error_releases_chip_select() {
    let (s, mut c) = up(exynos_usi_model::SPI_CONFIG);
    let slow = spi::Client { max_hz: 123, ..SPI };
    assert_eq!(
        s.run(slow.write(&mut c, &s, &[1])),
        Err(Error::Invalid(Invalid::Clock))
    );
    assert!(s.with_device(|m, _| m.spi.messages.is_empty()));
    for f in [Fault::Stall, Fault::Overrun] {
        s.with_device(|m, _| m.inject(f));
        assert!(s.run(SPI.write(&mut c, &s, &[1])).is_err());
        assert!(s.with_device(|m, _| m.spi.active().is_none()));
        assert_eq!(c.state(), State::Running);
    }
    s.run(SPI.write(&mut c, &s, &[1, 2, 3])).unwrap();
}

#[test]
fn uart_line_errors_and_ack() {
    let (s, mut c) = up(UART);
    c.uart_interrupts(true, false).unwrap();
    let handler = c.irq_handle().unwrap();
    s.with_device(|m, _| m.receive(0xff, 4));
    assert!(s.irq_asserted());
    assert!(c.on_irq(handler.take_irq().unwrap()).unwrap());
    assert!(!s.irq_asserted());
    assert_eq!(
        c.get().unwrap().unwrap(),
        exynos_usi::RxByte {
            byte: 0xff,
            errors: 4
        }
    );
    assert_eq!(c.get().unwrap(), None);
    assert!(c.put(43).unwrap());
    s.with_device(|m, _| assert_eq!(m.console, [43]));
}

proptest! {
    #[test]
    fn packets_share_one_cs(t in prop::collection::vec(any::<u8>(),1..335)){
        let (s,mut c)=up(exynos_usi_model::SPI_CONFIG);
        let mut b=vec![0;t.len()];
        s.run(c.transfer(&s,SPI,&mut [Transfer::Write(&[0xc0]),Transfer::Duplex(&t,&mut b)])).unwrap();
        prop_assert_eq!(&t,&b);
        s.with_device(|m,_|assert_eq!(m.spi.messages,[(0,[vec![0xc0],t].concat())]));
    }
    #[test]
    fn rate_is_best_in_quotient(clock in 1_000_000u32..300_000_000,speed in 1200u32..4_000_000){
        if let Some((d,f))=wire::baud(clock,speed){
            let base=(u32::from(d)+1)*16;
            let error=|n|speed.abs_diff(clock/n);
            prop_assert_eq!(error(base+u32::from(f)),(base..base+16).map(error).min().unwrap());
        }else{
            prop_assert!(clock/speed<16);
        }
    }
    #[test]
    fn timing(input in 48_000_000u32..280_000_000,hz in 100_000u32..=1_000_000){
        let t=wire::timing(input,hz).unwrap();
        let factor=if hz>900_000{17}else{16};
        prop_assert_eq!(u32::from(t.div),input/hz/factor);
        prop_assert_eq!((!t.high).count_ones(),t.high.trailing_zeros());
    }
}

#[test]
fn send() {
    let mut port = Controller::new(ZeroMmio, exynos_usi_model::SPI_CONFIG).unwrap();
    let h = NopHal::new();
    let f = port.start(&h);
    assert_send(&f);
    println!("start {}", size_of_val(&f));
    drop(f);
    let f = SPI.write(&mut port, &h, &[1]);
    assert_send(&f);
    println!("write {}", size_of_val(&f));
    drop(f);
    let f = EEPROM.write_read(&mut port, &h, &[2], &mut []);
    assert_send(&f);
    println!("write_read {}", size_of_val(&f));
}

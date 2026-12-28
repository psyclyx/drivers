//! Integrated serial engine DMA and external GPI using distinct MMIO windows.
mod common;
use common::{EEPROM, I2C, SPI, UART, fast, world};
use hw::{BusAddr, Mmio, NopHal, dma::HostDma, testing::ZeroMmio, time::us};
use i2c::{BusError, ErrorKind};
use i2c_model::BusEvent;
use qcom_geni::{
    DmaController, Error, Fault, Gsi, Invalid, Payloads, Protocol, SeDma, State, Unsupported, Wait,
    regs,
};
use qcom_geni_model::{Fault as Injection, GeniModel, ModelConfig};
use qcom_gpi::{Buffers, Config, Controller as Gpi, regs::GPII};
use qcom_gpi_model::{Injection as GpiFault, Model};
use sim::{DMA_BASE, Device, Sim, SimDma, SimMmio};
use spi::{Spi, Transfer};
fn data<D: Device>(s: &Sim<D>, n: usize) -> Payloads<SimDma<D>> {
    Payloads {
        tx: s.alloc(n, 64),
        rx: s.alloc(n, 64),
    }
}
fn exclusive(protocol: Protocol) -> Sim<GeniModel> {
    Sim::new(
        GeniModel::new(ModelConfig {
            protocol: protocol.id(),
            depth: 0,
            gsi_only: true,
            ..ModelConfig::new(protocol.id())
        }),
        DMA_BASE,
    )
}
fn pair(s: &Sim<Model>, protocol: dma::gpi::Protocol) -> Gpi<SimMmio<Model>, SimDma<Model>> {
    let buffers = Buffers {
        tx: s.alloc(256, 256),
        rx: s.alloc(256, 256),
        events: s.alloc(256, 256),
    };
    Gpi::new(s.mmio(), buffers, Config::new(3, protocol)).unwrap()
}
#[test]
fn validate_payloads_and_protocol() {
    let buf = |addr| HostDma::new([0; 16], BusAddr(addr));
    for addr in [0, 1, 15, u64::MAX - 15] {
        assert_eq!(
            Payloads {
                tx: buf(0),
                rx: buf(addr)
            }
            .validate(),
            Err(dma::Error::Invalid(if addr > 15 {
                dma::Invalid::Overflow
            } else {
                dma::Invalid::Overlap
            }))
        );
    }
    let s = exclusive(I2C);
    assert!(DmaController::new(s.mmio(), SeDma::new(), &s, data(&s, 16), fast(UART)).is_err());
    let mut direct =
        DmaController::new(s.mmio(), SeDma::new(), &s, data(&s, 16), fast(I2C)).unwrap();
    assert_eq!(
        s.run(direct.start(&s)),
        Err(Error::Unsupported(Unsupported::Gsi))
    );
    let gp = Sim::new(Model::default(), DMA_BASE);
    let engine = Gsi::new(pair(&gp, dma::gpi::Protocol::Spi), false);
    let mut gsi = DmaController::new(s.mmio(), engine, &gp, data(&gp, 16), fast(I2C)).unwrap();
    assert_eq!(
        gp.run(gsi.start(&gp)),
        Err(Error::Unsupported(Unsupported::Dma))
    );
    assert_eq!(s.mmio().read(regs::SE_GENI_DMA_MODE_EN), 0);
}
#[test]
fn integrated_spi_fragments_hold_select() {
    let s = world(Protocol::Spi);
    let mut c =
        DmaController::new(s.mmio(), SeDma::new(), &s, data(&s, 4), fast(Protocol::Spi)).unwrap();
    s.run(async {
        c.start(&s).await.unwrap();
        assert_eq!(s.mmio().read(regs::SE_GENI_DMA_MODE_EN), 1);
        let mut selection = spi::external::Select::new(spi::external::Config {
            cs: SPI.cs,
            setup: us(1),
            hold: us(2),
        });
        let mut edges = vec![];
        let mut port = selection.port(&mut c, |on| {
            edges.push(on);
            Ok::<(), hw::Kind>(())
        });
        let mut output = [0; 7];
        Spi::transfer(
            &mut port,
            &s,
            SPI,
            &mut [
                Transfer::Write(&[8, 7]),
                Transfer::Duplex(&[6, 5, 4, 3, 2, 1, 0], &mut output),
            ],
        )
        .await
        .unwrap();
        assert_eq!(output, [6, 5, 4, 3, 2, 1, 0]);
        assert_eq!(edges, [true, false]);
        s.with_device(|m, _| {
            assert_eq!(m.spi.messages, [(0, vec![8, 7, 6, 5, 4, 3, 2, 1, 0])]);
            assert_eq!(m.spi.active(), None);
        });
        c.stop(&s).await.unwrap();
    });
}
#[test]
fn direct_i2c_boundaries_and_recovery() {
    let s = world(I2C);
    let mut c = DmaController::new(s.mmio(), SeDma::new(), &s, data(&s, 8), fast(I2C)).unwrap();
    s.run(async {
        c.start(&s).await.unwrap();
        assert_eq!(
            EEPROM.write_read(&mut c, &s, &[19], &mut [0; 9]).await,
            Err(Error::Invalid(Invalid::Length))
        );
        assert!(s.with_device(|m, _| m.i2c.events().is_empty()));
        let mut result = [0; 4];
        EEPROM
            .write_read(&mut c, &s, &[19], &mut result)
            .await
            .unwrap();
        assert_eq!(result, [19, 20, 21, 22]);
        s.with_device(|m, _| {
            assert_eq!(
                m.i2c
                    .events()
                    .iter()
                    .filter(|e| matches!(e, BusEvent::Stop))
                    .count(),
                1
            );
        });
        for (fault, expected) in [
            (Injection::Bus, ErrorKind::Io),
            (Injection::Short, ErrorKind::Io),
            (Injection::Arbitration, ErrorKind::ArbitrationLost),
            (Injection::Stall, ErrorKind::Timeout),
        ] {
            s.with_device(|m, _| m.inject(fault));
            let err = EEPROM.send(&mut c, &s, &[11]).await.unwrap_err();
            assert_eq!(err.bus_kind(), expected);
            assert_eq!(c.state(), State::Running);
            EEPROM.send(&mut c, &s, &[42]).await.unwrap();
        }
        c.stop(&s).await.unwrap();
    });
}
#[test]
fn cancellation_requires_a_completed_dma_reset() {
    let s = world(Protocol::Spi);
    let mut c =
        DmaController::new(s.mmio(), SeDma::new(), &s, data(&s, 8), fast(Protocol::Spi)).unwrap();
    s.run(c.start(&s)).unwrap();
    for cancelled in [false, true] {
        s.with_device(|m, _| m.inject(Injection::DmaReset));
        assert!(s.run_within(us(30), SPI.write(&mut c, &s, &[44])).is_none());
        assert_eq!(c.state(), State::Busy);
        assert_eq!(
            s.run(SPI.write(&mut c, &s, &[42])),
            Err(Error::Invalid(Invalid::State))
        );
        if cancelled {
            assert!(s.run_within(us(30), c.stop(&s)).is_none());
            assert_eq!(c.state(), State::Handoff);
        } else {
            assert!(matches!(
                s.run(c.stop(&s)),
                Err(Error::Timeout {
                    waiting_for: Wait::DmaReset,
                    ..
                })
            ));
            assert_eq!(c.state(), State::Failed);
        }
        s.run(c.stop(&s)).unwrap();
        assert_eq!(s.mmio().read(regs::SE_DMA_DEBUG_REG0), 0);
        s.run(c.start(&s)).unwrap();
    }
    s.run(c.stop(&s)).unwrap();
}
#[test]
fn gsi_only_spi_uses_the_external_dma_and_bus() {
    let se = exclusive(Protocol::Spi);
    let mut model = Model::default();
    model.spi = model.spi.with(0, spi_model::Loopback);
    let s = Sim::new(model, BusAddr(0x7_0000_0000));
    let provider = Gsi::new(pair(&s, dma::gpi::Protocol::Spi), false);
    let mut c =
        DmaController::new(se.mmio(), provider, &s, data(&s, 4), fast(Protocol::Spi)).unwrap();
    s.run(async {
        c.start(&s).await.unwrap();
        assert_eq!(c.detected().unwrap().tx_depth, 0);
        assert_eq!(
            spi::external::Preflight::preflight(&mut c, SPI, spi::Word::Byte, 5),
            Err(Unsupported::External.into())
        );
        assert_eq!(se.mmio().read(regs::SE_GSI_EVENT_EN), 15);
        let mut bytes = [0; 11];
        SPI.write_read(&mut c, &s, &[0x44, 87], &mut bytes, 0xa5)
            .await
            .unwrap();
        assert_eq!(bytes, [0xa5; 11]);
        s.with_device(|m, _| {
            assert_eq!(m.spi.messages.len(), 1);
            assert_eq!(m.spi.messages[0].1.len(), 13);
            assert_eq!(m.spi.active(), None);
        });
        s.with_device(|m, _| m.inject(GpiFault::Short));
        assert!(SPI.write(&mut c, &s, &[4, 5]).await.is_err());
        SPI.write(&mut c, &s, &[4, 5]).await.unwrap();
        c.stop(&s).await.unwrap();
        assert_eq!(se.mmio().read(regs::SE_GSI_EVENT_EN), 0);
    });
    let trace = s.records();
    assert_eq!(probe::audit::fences(&trace, GPII).count(), 0);
    assert_eq!(probe::audit::sync(&trace, GPII).count(), 0);
    let (payloads, provider) = c.into_buffers();
    let _rings = provider.into_engine().into_buffers();
    assert!(payloads.validate().is_ok());
}
#[test]
fn gsi_shared_i2c_and_status_translation() {
    let se = exclusive(I2C);
    let mut model = Model::default();
    model
        .i2c
        .attach(EEPROM.addr, i2c_model::Eeprom::from_fn(|i| i));
    let s = Sim::new(model, DMA_BASE);
    let transport = Gsi::new(pair(&s, dma::gpi::Protocol::I2c), true);
    let mut c = DmaController::new(se.mmio(), transport, &s, data(&s, 8), fast(I2C)).unwrap();
    s.run(async {
        c.start(&s).await.unwrap();
        let mut read = [0; 3];
        EEPROM
            .write_read(&mut c, &s, &[69], &mut read)
            .await
            .unwrap();
        assert_eq!(read, [69, 70, 71]);
        s.with_device(|m, _| {
            assert_eq!(m.fetched[0].1[3] >> 16, 0x30);
            assert_eq!(m.fetched.last().unwrap().1[3] >> 16, 0x31);
            assert!(!m.locked());
        });
        let absent = i2c::Client::new(i2c::Addr::new(0x33));
        assert_eq!(
            absent.send(&mut c, &s, &[1]).await,
            Err(Error::Device(Fault::Nak))
        );
        for (inj, expected) in [
            (GpiFault::Notify(1 << 13), Fault::Arbitration),
            (GpiFault::Status(1 << 8), Fault::Bus),
        ] {
            s.with_device(|m, _| m.inject(inj));
            assert_eq!(
                EEPROM.send(&mut c, &s, &[1]).await,
                Err(Error::Device(expected))
            );
        }
        c.stop(&s).await.unwrap();
        assert_eq!(s.with_device(|m, _| m.states()), [0; 3]);
    });
}
#[test]
fn split_writes_keep_memory_in_whole_units() {
    // linux: geni_i2c_split_dma_tx_xfer.
    for (total, n) in (1..=48).map(|n| (n % 2 == 0, n)) {
        let se = exclusive(I2C);
        let mut model = Model::new(qcom_gpi_model::ModelConfig {
            chain_total: total,
            ..qcom_gpi_model::ModelConfig::default()
        });
        model
            .i2c
            .attach(EEPROM.addr, i2c_model::Eeprom::from_fn(|i| i));
        let s = Sim::new(model, DMA_BASE);
        let transport = Gsi::new(pair(&s, dma::gpi::Protocol::I2c), true).split();
        let mut c = DmaController::new(se.mmio(), transport, &s, data(&s, 64), fast(I2C)).unwrap();
        let bytes: Vec<u8> = (0..n).map(|i| i as u8 ^ 0xa5).collect();
        let mut got = [0; 3];
        s.run_within(us(100_000), async {
            c.start(&s).await?;
            EEPROM.send(&mut c, &s, &bytes).await?;
            EEPROM.write_read(&mut c, &s, &[4], &mut got).await?;
            c.stop(&s).await
        })
        .expect("bounded")
        .unwrap();
        s.with_device(|m, _| {
            let sent: Vec<u8> = m
                .i2c
                .events()
                .iter()
                .filter_map(|e| match e {
                    BusEvent::Write { byte, .. } => Some(*byte),
                    _ => None,
                })
                .collect();
            assert_eq!(sent[..n], bytes);
            // Lock, configuration and command come first.
            let parts: Vec<_> = m.fetched[3..]
                .iter()
                .take_while(|(_, w)| w[3] >> 16 != 0x31)
                .map(|(_, w)| (w[3] >> 16, w[2] as usize, w[3] & 0x301))
                .collect();
            let mut expected = vec![];
            if n >= 16 {
                expected.push((0x10, n / 16 * 16, 1));
            }
            for rest in [(n % 16).min(8), (n % 16).saturating_sub(8)] {
                if rest != 0 {
                    expected.push((0x11, rest, 1));
                }
            }
            expected.last_mut().unwrap().2 = 0x200;
            assert_eq!(parts, expected, "{n} bytes");
        });
    }
}
#[test]
fn split_writes_need_an_aligned_mapping() {
    let h = NopHal::new();
    let mem = |addr| HostDma::new([0; 64], BusAddr(addr));
    for (addr, ok) in [(0x1000, true), (0x1008, false)] {
        let engine = Gpi::new(
            ZeroMmio,
            Buffers {
                tx: mem(128),
                rx: mem(192),
                events: mem(256),
            },
            Config::new(0, dma::gpi::Protocol::I2c),
        )
        .unwrap();
        let payloads = Payloads {
            tx: mem(addr),
            rx: mem(0x2000),
        };
        let transport = Gsi::new(engine, true).split();
        let made = DmaController::new(ZeroMmio, transport, &h, payloads, fast(I2C));
        assert_eq!(made.is_ok(), ok);
    }
}
#[test]
fn a_nak_in_a_split_write_recovers() {
    let se = exclusive(I2C);
    let s = Sim::new(Model::default(), DMA_BASE);
    let transport = Gsi::new(pair(&s, dma::gpi::Protocol::I2c), true).split();
    let mut c = DmaController::new(se.mmio(), transport, &s, data(&s, 64), fast(I2C)).unwrap();
    s.run_within(us(100_000), async {
        c.start(&s).await.unwrap();
        assert_eq!(
            EEPROM.send(&mut c, &s, &[1; 27]).await,
            Err(Error::Device(Fault::Nak))
        );
        assert_eq!(c.state(), State::Running);
        s.with_device(|m, _| {
            m.i2c.attach(EEPROM.addr, i2c_model::Eeprom::from_fn(|i| i));
        });
        EEPROM.send(&mut c, &s, &[1; 27]).await.unwrap();
        c.stop(&s).await.unwrap();
    })
    .expect("bounded");
}
#[test]
fn send_dma_futures() {
    let h = NopHal::new();
    let mem = |addr| HostDma::new([0; 64], BusAddr(addr));
    let payloads = || Payloads {
        tx: mem(0),
        rx: mem(64),
    };
    let mut c = DmaController::new(ZeroMmio, SeDma::new(), &h, payloads(), fast(I2C)).unwrap();
    let engine = Gpi::new(
        ZeroMmio,
        Buffers {
            tx: mem(128),
            rx: mem(192),
            events: mem(256),
        },
        Config::new(0, dma::gpi::Protocol::Spi),
    )
    .unwrap();
    let mut gsi = DmaController::new(
        ZeroMmio,
        Gsi::new(engine, true),
        &h,
        payloads(),
        fast(Protocol::Spi),
    )
    .unwrap();
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("dma_start {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("dma_stop {}", size_of_val(&f));
    }
    {
        let f = EEPROM.send(&mut c, &h, &[1]);
        hw::testing::assert_send(&f);
        println!("dma_i2c {}", size_of_val(&f));
    }
    {
        let f = gsi.start(&h);
        hw::testing::assert_send(&f);
        println!("gpi_start {}", size_of_val(&f));
    }
    {
        let f = gsi.stop(&h);
        hw::testing::assert_send(&f);
        println!("gpi_stop {}", size_of_val(&f));
    }
    {
        let f = SPI.write(&mut gsi, &h, &[1]);
        hw::testing::assert_send(&f);
        println!("gpi_spi {}", size_of_val(&f));
    }
}

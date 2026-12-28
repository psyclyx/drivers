//! SM8850 wrappers: deep FIFOs, both I²C sequencers and the hub.
mod common;
use common::{EEPROM, I2C, SPI, UART};
use core::time::Duration;
use hw::{Bound, Mmio, time::ms};
use probe::fault::{Faulty, Removal};
use qcom_geni::{
    Config, Controller, DmaController, Error, Fault, Payloads, Protocol, SeDma, State, Unsupported,
    Wrapper, regs, wire,
};
use qcom_geni_model::{Fault as Inject, GeniModel, ModelConfig};
use sim::{DMA_BASE, Sim};
use spi::{Spi, Transfer};

const LIMIT: Duration = Duration::from_secs(10);

fn fast(mut c: Config) -> Config {
    let b = Bound::new(ms(1), Duration::from_micros(5));
    c.timeouts.cancel = b;
    c.timeouts.spi = b;
    c.timeouts.i2c = b;
    c
}

fn world(config: ModelConfig) -> Sim<GeniModel> {
    let mut m = GeniModel::new(config);
    m.spi = spi_model::TargetBus::default().with(0, spi_model::Loopback);
    m.i2c = i2c_model::TargetBus::new().with(EEPROM.addr, i2c_model::Eeprom::from_fn(|i| i));
    Sim::new(m, DMA_BASE)
}

#[test]
fn deep_fifos_use_the_wide_field() {
    // Seven bits: the SM4350 mask would see an empty FIFO.
    let s = world(ModelConfig {
        depth: 64,
        ..ModelConfig::new(1)
    });
    let cfg = fast(Config::sm8850(Protocol::Spi, 19_200_000));
    let mut old = cfg;
    old.wrapper = Wrapper::Holi;
    assert_eq!(
        Controller::new(s.mmio(), old).err(),
        Some(Error::Unsupported(Unsupported::Geometry))
    );
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    assert_eq!((c.detected().tx_depth, c.detected().rx_depth), (64, 64));
    let mut got = [0; 700];
    let sent: [u8; 700] = core::array::from_fn(|i| i as u8);
    s.run_within(LIMIT, async {
        c.start(&s).await?;
        c.transfer(&s, SPI, &mut [Transfer::Duplex(&sent, &mut got)])
            .await?;
        c.stop(&s).await
    })
    .expect("bounded")
    .unwrap();
    assert_eq!(got, sent);
}

#[test]
fn each_sequencer_gets_its_own_timing() {
    for (hardware_i2c, counters) in [
        (false, 5 << 20 | 11 << 10 | 0x16),
        (true, 7 << 20 | 10 << 10 | 0x18),
    ] {
        let s = world(ModelConfig {
            hardware_i2c,
            ..ModelConfig::new(3)
        });
        let mut c = Controller::new(s.mmio(), fast(Config::sm8850(I2C, 19_200_000))).unwrap();
        assert_eq!(c.detected().hardware_i2c, hardware_i2c);
        let mut buf = [0; 5];
        s.run_within(LIMIT, async {
            c.start(&s).await?;
            EEPROM.write_read(&mut c, &s, &[9], &mut buf).await
        })
        .expect("bounded")
        .unwrap();
        assert_eq!(buf, [9, 10, 11, 12, 13]);
        assert_eq!(s.mmio().read(regs::SE_I2C_SCL_COUNTERS), counters);
    }
    assert!(wire::i2c_timing_sm8850(3_400_000).is_none());
}

#[test]
fn a_held_line_blocks_cancel_until_it_is_free() {
    for (hardware_i2c, blocked) in [(true, true), (false, false)] {
        let s = world(ModelConfig {
            hardware_i2c,
            ..ModelConfig::new(3)
        });
        let mut c = Controller::new(s.mmio(), fast(Config::sm8850(I2C, 19_200_000))).unwrap();
        let mut buf = [0; 5];
        s.run_within(LIMIT, async {
            c.start(&s).await.unwrap();
            s.with_device(|m, _| {
                m.inject(Inject::Stall);
                m.hold_sda(true);
            });
            EEPROM
                .write_read(&mut c, &s, &[9], &mut buf)
                .await
                .unwrap_err();
            let stopped = c.stop(&s).await;
            if blocked {
                assert_eq!(stopped, Err(Error::Device(Fault::Lines)));
                assert_eq!(c.state(), State::Failed);
                s.with_device(|m, _| m.hold_sda(false));
                c.stop(&s).await.unwrap();
            } else {
                stopped.unwrap();
            }
            s.with_device(|m, _| m.hold_sda(false));
            c.start(&s).await.unwrap();
            EEPROM.write_read(&mut c, &s, &[9], &mut buf).await.unwrap();
        })
        .expect("bounded");
        assert_eq!(buf[4], 13);
        assert_eq!(s.with_device(|m, _| m.violations()), 0);
    }
}

#[test]
fn the_hub_is_pio_without_geometry_or_clock_index() {
    let s = world(ModelConfig {
        hub: true,
        ..ModelConfig::new(3)
    });
    let cfg = fast(Config::sm8850_hub(400_000));
    assert_eq!(
        Controller::new(s.mmio(), fast(Config::sm8850(I2C, 19_200_000))).err(),
        Some(Error::Unsupported(Unsupported::Geometry))
    );
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    assert_eq!(c.detected().tx_depth, 16);
    let mut buf = [0; 90];
    s.run_within(LIMIT, async {
        c.start(&s).await?;
        EEPROM.write_read(&mut c, &s, &[1], &mut buf).await?;
        c.stop(&s).await
    })
    .expect("bounded")
    .unwrap();
    assert_eq!(buf, core::array::from_fn(|i| i as u8 + 1));
    assert_eq!(s.with_device(|m, _| m.violations()), 0);

    let data = Payloads {
        tx: s.alloc(16, 64),
        rx: s.alloc(16, 64),
    };
    let mut dma = DmaController::new(s.mmio(), SeDma::new(), &s, data, cfg).unwrap();
    assert_eq!(
        s.run_within(LIMIT, dma.start(&s)).expect("bounded"),
        Err(Error::Unsupported(Unsupported::Hub))
    );
    let mut uart = cfg;
    uart.protocol = UART;
    assert_eq!(
        Controller::new(s.mmio(), uart).err(),
        Some(Error::Unsupported(Unsupported::Hub))
    );
}

#[test]
fn removal_ends_in_gone() {
    let run = |k| {
        let s = world(ModelConfig {
            hardware_i2c: true,
            ..ModelConfig::new(3)
        });
        let gone = Removal::after(k);
        let m = Faulty::new(s.mmio(), &gone);
        let r = s
            .run_within(LIMIT, async {
                let mut c = Controller::new(&m, fast(Config::sm8850(I2C, 19_200_000)))?;
                c.start(&s).await?;
                let mut buf = [0; 5];
                EEPROM.write_read(&mut c, &s, &[9], &mut buf).await?;
                s.with_device(|m, _| m.inject(Inject::Stall));
                let stalled = EEPROM.write_read(&mut c, &s, &[9], &mut buf).await;
                match stalled {
                    Err(Error::Gone) => Err(Error::Gone),
                    Err(_) => c.stop(&s).await,
                    Ok(()) => panic!("the stalled command finished"),
                }
            })
            .expect("bounded");
        (r, gone.accesses(), gone.lost_reads())
    };
    let (clean, n, _) = run(u64::MAX);
    clean.unwrap();
    for k in 0..n {
        let (r, _, lost) = run(k);
        assert!(
            r == Err(Error::Gone) || (r.is_ok() && lost == 0),
            "{k} of {n}: {r:?}"
        );
    }
}

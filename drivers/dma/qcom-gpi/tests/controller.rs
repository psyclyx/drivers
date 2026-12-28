//! Paired TX/RX operation, two interrupt modes and fault recovery.
use dma::gpi::{
    Clock, I2c, Inline, Operation, Progress, Protocol, Request, Spi, Transfer, Tx, Uart,
};
use hw::{Bound, BusAddr, DmaBuffer, NopHal, Segment, dma::HostDma, testing::ZeroMmio, time::us};
use qcom_gpi::{
    Buffers, Config, Controller, Error, Fault, Invalid, State, UartCommand, Wait,
    regs::{self, CH_RING_BASE_MSB, CH_SCRATCH_0},
};
use qcom_gpi_model::{Injection, Model, ModelConfig};
use sim::{Sim, SimDma, SimMmio};
const SPI: Spi = Spi {
    select: 1,
    bits: 8,
    cpol: true,
    cpha: false,
    loopback: false,
    active_high: false,
    fragment: false,
    delay: 0,
    setup: 3,
    gap: 4,
};
const CLK: Clock = Clock {
    index: 1,
    divider: 12,
};
type Unit = Controller<SimMmio<Model>, SimDma<Model>>;
fn world(protocol: Protocol, first: bool) -> (Sim<Model>, Unit) {
    let mut model = Model::new(ModelConfig {
        command_delay: 1,
        tx_first: first,
        ..ModelConfig::default()
    });
    model.spi = model.spi.with(1, spi_model::Loopback);
    model.i2c.attach(
        i2c::Addr::new(0x24),
        i2c_model::Eeprom::from_fn(|b| b ^ 0x33),
    );
    let s = Sim::new(model, BusAddr(0x3_ffff_fc00));
    let buffers = Buffers {
        tx: s.alloc(64, 64),
        rx: s.alloc(64, 64),
        events: s.alloc(128, 128),
    };
    let mut cfg = Config::new(4, protocol);
    cfg.timeouts.command = Bound::new(us(100), us(2));
    cfg.timeouts.transaction = Bound::new(us(100), us(2));
    let controller = Controller::new(s.mmio(), buffers, cfg).unwrap();
    (s, controller)
}
fn request() -> Request {
    Request::Transfer(Transfer {
        clock: CLK,
        operation: Operation::Spi(SPI),
        tx: Some(Tx::Immediate(Inline::new(&[0x30, 0x94]).unwrap())),
        rx: None,
    })
}
#[test]
fn duplex_in_either_order_and_wrap() {
    for tx_first in [false, true] {
        let (s, mut c) = world(Protocol::Spi, tx_first);
        let out = s.alloc(64, 64);
        let req = Request::Transfer(Transfer {
            clock: CLK,
            operation: Operation::Spi(SPI),
            tx: Some(Tx::Immediate(Inline::new(&[1, 2, 3, 4]).unwrap())),
            rx: Some(Segment::new(out.bus_addr(), 4)),
        });
        s.run(async {
            c.start(&s).await.unwrap();
            s.with_device(|m, _| {
                assert_eq!(m.states(), [2, 2, 1]);
                assert_eq!(m.reg(CH_SCRATCH_0), 0x1_0014);
                assert_eq!(m.reg(CH_SCRATCH_0.at(1, 128)), 0x14);
                assert_eq!(m.reg(CH_RING_BASE_MSB), 3);
            });
            for _ in 0..9 {
                let irq = c.irq_handle().unwrap();
                c.submit(&s, req).unwrap();
                assert!(c.queues().state().is_none());
                assert_eq!(
                    c.submit(&s, Request::Lock),
                    Err(Error::Invalid(Invalid::Pending))
                );
                assert!(s.irq_asserted());
                assert_eq!(c.on_irq(irq.take_irq().unwrap()), Ok(true));
                assert!(!s.irq_asserted());
                assert_eq!(c.poll(&s), Ok(Progress::Pending));
                let Progress::Done(done) = c.poll(&s).unwrap() else {
                    panic!()
                };
                assert_eq!((done.tx, done.rx), (4, 4));
                out.sync_for_cpu(0, 4);
                assert_eq!(out.read_u32_le(0), 0x0403_0201);
                out.sync_for_device(0, 4);
            }
            let saved = c.queues().state().unwrap();
            assert_eq!((saved.tx, saved.rx, saved.event), (3, 1, 2));
            c.pause(&s).await.unwrap();
            assert_eq!(s.with_device(|m, _| m.states()), [3, 3, 1]);
            assert!(c.submit(&s, req).is_err());
            c.resume(&s).await.unwrap();
            assert_eq!(c.queues().state(), Some(saved));
            c.execute(&s, req).await.unwrap();
            c.stop(&s).await.unwrap();
            assert_eq!(s.with_device(|m, _| m.states()), [0; 3]);
        });
    }
}
#[test]
fn shared_i2c_repeated_start_and_nak() {
    let (s, mut c) = world(Protocol::I2c, false);
    let rx = s.alloc(8, 8);
    let target = I2c {
        address: 0x24,
        low: 10,
        high: 7,
        cycle: 24,
        delay: 0,
        noise: 0,
        stretch: true,
    };
    let write = Transfer {
        clock: CLK,
        operation: Operation::I2c(target),
        tx: Some(Tx::Immediate(Inline::new(&[7]).unwrap())),
        rx: None,
    };
    s.run(async {
        c.start(&s).await.unwrap();
        assert_eq!(
            c.submit(&s, Request::Unlock),
            Err(Error::Invalid(Invalid::Lock))
        );
        c.execute(&s, Request::Lock).await.unwrap();
        assert!(c.queues().locked() && s.with_device(|m, _| m.locked()));
        assert!(c.pause(&s).await.is_err());
        c.execute(&s, Request::Transfer(write)).await.unwrap();
        let read = Transfer {
            clock: CLK,
            operation: Operation::I2c(I2c {
                stretch: false,
                ..target
            }),
            tx: None,
            rx: Some(Segment::new(rx.bus_addr(), 2)),
        };
        c.execute(&s, Request::Transfer(read)).await.unwrap();
        rx.sync_for_cpu(0, 2);
        assert_eq!(rx.read_u16_le(0), 0x3b34);
        c.execute(&s, Request::Unlock).await.unwrap();
        assert!(!c.queues().locked());
        let missing = Request::Transfer(Transfer {
            operation: Operation::I2c(I2c {
                address: 0x40,
                ..target
            }),
            ..write
        });
        assert_eq!(
            c.execute(&s, missing).await,
            Err(Error::Device(Fault::Transfer(64)))
        );
        c.stop(&s).await.unwrap();
    });
}
#[test]
fn uart_stale_and_flow_control() {
    let (s, mut c) = world(Protocol::Uart, false);
    let format = Uart {
        command: 1,
        size: 4,
        stops: 0,
        parity: 0,
        flags: 1,
        hunt: Some(b'!'),
        stale: 160,
        rfr: 4,
    };
    let x = Transfer {
        clock: CLK,
        operation: Operation::Uart(format),
        tx: Some(Tx::Immediate(Inline::new(b"ab").unwrap())),
        rx: None,
    };
    s.run(async {
        c.start(&s).await.unwrap();
        for command in [
            UartCommand::Ready,
            UartCommand::Stale,
            UartCommand::NotReady,
        ] {
            c.uart(&s, command).await.unwrap();
        }
        c.execute(&s, Request::Transfer(x)).await.unwrap();
        s.with_device(|m, _| {
            assert_eq!(&m.commands[5..8], &[(1, 33), (1, 32), (1, 34)]);
            assert_eq!(m.uart_out, b"ab");
        });
        c.stop(&s).await.unwrap();
    });
}
#[test]
fn timeout_and_late_completion() {
    let (s, mut c) = world(Protocol::Spi, true);
    s.run(async {
        s.with_device(|m, _| m.inject(Injection::HoldCommand));
        assert!(matches!(
            c.start(&s).await,
            Err(Error::Timeout {
                waiting_for: Wait::Event,
                ..
            })
        ));
        assert_eq!(c.state(), State::Failed);
        s.with_device(|m, _| m.release());
        c.stop(&s).await.unwrap();
        s.with_device(|m, _| m.inject(Injection::RejectCommand));
        assert_eq!(c.start(&s).await, Err(Error::Device(Fault::State(15))));
        c.stop(&s).await.unwrap();
        c.start(&s).await.unwrap();
        s.with_device(|m, _| m.inject(Injection::Stall));
        assert!(matches!(
            c.execute(&s, request()).await,
            Err(Error::Timeout {
                waiting_for: Wait::Transaction,
                ..
            })
        ));
        assert!(c.queues().pending());
        c.stop(&s).await.unwrap();
        c.start(&s).await.unwrap();
        c.execute(&s, request()).await.unwrap();
        c.stop(&s).await.unwrap();
    });
}
#[test]
fn corrupt_and_unsolicited_events() {
    let (s, mut c) = world(Protocol::Spi, true);
    s.run(async {
        for bad in [
            Injection::Short,
            Injection::WrongPointer,
            Injection::InvalidChannel,
            Injection::BadCursor,
        ] {
            c.start(&s).await.unwrap();
            s.with_device(|m, _| m.inject(bad));
            let err = c.execute(&s, request()).await.unwrap_err();
            assert!(matches!(err, Error::Device(_)));
            assert_eq!(c.fault(), Some(err));
            assert_eq!(c.submit(&s, Request::Lock), Err(err));
            c.stop(&s).await.unwrap();
        }
        c.start(&s).await.unwrap();
        s.with_device(|m, _| m.inject(Injection::Stale));
        c.execute(&s, request()).await.unwrap();
        s.with_device(|m, _| m.inject(Injection::Notify(0x400)));
        c.submit(&s, request()).unwrap();
        let Progress::Notify(msg) = c.poll(&s).unwrap() else {
            panic!()
        };
        assert_eq!((msg.status, msg.timestamp, msg.count), (0x400, 0x1234, 1));
        assert!(matches!(c.poll(&s), Ok(Progress::Done(_))));
        c.stop(&s).await.unwrap();
    });
}
#[test]
fn irq_snapshot_and_unplug() {
    let (s, mut c) = world(Protocol::Spi, false);
    s.run(async {
        c.start(&s).await.unwrap();
        s.with_device(|m, _| m.inject(Injection::Global(0x0008_a037)));
        let irq = c.irq_handle().unwrap().take_irq().unwrap();
        assert_eq!(
            (irq.routine(), irq.class(), irq.code(), irq.channel()),
            (7, 3, 10, 1)
        );
        assert!(!s.irq_asserted());
        assert_eq!(
            c.on_irq(irq),
            Err(Error::Device(Fault::Global(0x0008_a037)))
        );
        c.stop(&s).await.unwrap();
        c.start(&s).await.unwrap();
        s.with_device(|m, _| m.inject(Injection::General(8)));
        assert_eq!(c.poll(&s), Err(Error::Device(Fault::General(8))));
        c.stop(&s).await.unwrap();
        c.start(&s).await.unwrap();
        s.with_device(|m, _| m.vanish());
        assert_eq!(c.poll(&s), Err(Error::Gone));
        assert_eq!(c.stop(&s).await, Err(Error::Gone));
    });
}
#[test]
fn old_fault_does_not_poison_a_resumed_or_reallocated_pair() {
    for paused in [true, false] {
        let (s, mut c) = world(Protocol::Spi, false);
        s.run(async {
            c.start(&s).await.unwrap();
            s.with_device(|m, _| m.inject(Injection::General(4)));
            let irq = c.irq_handle().unwrap().take_irq().unwrap();
            if paused {
                c.pause(&s).await.unwrap();
                c.resume(&s).await.unwrap();
            } else {
                c.stop(&s).await.unwrap();
                c.start(&s).await.unwrap();
            }
            assert_eq!(c.on_irq(irq), Err(Error::Invalid(Invalid::Stale)));
            assert_eq!(c.fault(), None);
            c.execute(&s, request()).await.unwrap();
            c.stop(&s).await.unwrap();
        });
    }
}

#[test]
fn lost_masks_or_geometry_never_start_transfers() {
    for r in [
        regs::CNTXT_SRC_IEOB_IRQ_MSK,
        regs::CNTXT_SRC_CH_IRQ_MSK,
        regs::CNTXT_SRC_EV_CH_IRQ_MSK,
        regs::CNTXT_GLOB_IRQ_EN,
        regs::CNTXT_GPII_IRQ_EN,
        regs::CNTXT_INTSET,
        regs::EV_CNTXT_0,
        regs::EV_R_LENGTH,
        regs::EV_RING_BASE_LSB,
        regs::EV_RING_BASE_MSB,
        regs::CH_CNTXT_0,
        regs::CH_R_LENGTH,
        regs::CH_RING_BASE_LSB,
        regs::CH_RING_BASE_MSB,
        regs::CH_SCRATCH_0,
        regs::CH_CNTXT_0.at(1, 128),
        regs::CH_R_LENGTH.at(1, 128),
        regs::CH_RING_BASE_LSB.at(1, 128),
        regs::CH_RING_BASE_MSB.at(1, 128),
        regs::CH_SCRATCH_0.at(1, 128),
    ] {
        let (s, mut c) = world(Protocol::Spi, false);
        s.with_device(|m, _| m.inject(Injection::Ignore(r.offset)));
        s.run(async {
            assert_eq!(c.start(&s).await, Err(Fault::Write(r.offset).into()));
            assert_eq!(c.state(), State::Failed);
            s.with_device(|m, _| {
                assert!(!m.commands.iter().any(|&(_, op)| op == 1));
                assert_eq!(m.fetched, []);
            });
            c.stop(&s).await.unwrap();
            assert_eq!(s.with_device(|m, _| m.states()), [0; 3]);
            c.start(&s).await.unwrap();
            c.execute(&s, request()).await.unwrap();
            c.stop(&s).await.unwrap();
        });
    }
}

#[test]
fn cancelled_stop_reaps_each_reset_and_deallocation_exactly_once() {
    let teardown = [(0, 2), (1, 2), (0, 9), (0, 10), (1, 9), (1, 10), (2, 10)];
    for elapsed in (0..14).step_by(2) {
        let (s, mut c) = world(Protocol::Spi, false);
        s.run(c.start(&s)).unwrap();
        c.submit(&s, request()).unwrap();
        s.with_device(|m, _| m.commands.clear());
        assert!(s.run_within(us(elapsed), c.stop(&s)).is_none());
        assert!(c.queues().pending());
        s.run(c.stop(&s)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.commands, teardown, "cancel at {elapsed}us");
            assert_eq!(m.states(), [0; 3]);
        });
        assert!(!c.queues().pending());
        s.run(c.start(&s)).unwrap();
        s.run(c.execute(&s, request())).unwrap();
        s.run(c.stop(&s)).unwrap();
    }
}

#[test]
fn a_lost_reset_ack_cannot_complete_the_next_deallocation() {
    let (s, mut c) = world(Protocol::Spi, false);
    s.run(c.start(&s)).unwrap();
    s.run(c.pause(&s)).unwrap();
    s.with_device(|m, _| {
        m.commands.clear();
        m.inject(Injection::Ignore(regs::CNTXT_SRC_CH_IRQ_CLR.offset));
    });
    assert!(s.run_within(us(0), c.stop(&s)).is_none());
    s.with_device(|m, _| m.inject(Injection::HoldCommand));
    assert!(s.run_within(us(10), c.stop(&s)).is_none());
    s.with_device(|m, _| {
        assert_eq!(m.commands, [(0, 9), (0, 10)]);
        assert_eq!(m.states(), [1, 3, 1]);
        m.release();
    });
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.states()), [0; 3]);
}

#[test]
fn lost_mask_at_shutdown_is_retryable_after_deallocation() {
    let (s, mut c) = world(Protocol::Spi, false);
    s.run(c.start(&s)).unwrap();
    let r = regs::CNTXT_TYPE_IRQ_MSK;
    s.with_device(|m, _| m.inject(Injection::Ignore(r.offset)));
    assert_eq!(s.run(c.stop(&s)), Err(Fault::Write(r.offset).into()));
    assert_eq!(c.state(), State::Failed);
    let commands = s.with_device(|m, _| {
        assert_ne!(m.reg(r), 0);
        assert_eq!(m.states(), [0; 3]);
        m.commands.len()
    });
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.reg(r), 0);
        assert_eq!(m.commands.len(), commands);
    });
}

#[test]
fn send_control() {
    let h = NopHal::new();
    let buf = |addr| HostDma::new([0; 64], BusAddr(addr));
    let mut c = Controller::new(
        ZeroMmio,
        Buffers {
            tx: buf(0),
            rx: buf(64),
            events: buf(128),
        },
        Config::new(2, Protocol::Spi),
    )
    .unwrap();
    {
        let f = c.start(&h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.stop(&h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = c.pause(&h);
        hw::testing::assert_send(&f);
        println!("pause {}", size_of_val(&f));
    }
    {
        let f = c.resume(&h);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
    {
        let f = c.execute(&h, request());
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = c.uart(&h, UartCommand::Stale);
        hw::testing::assert_send(&f);
        println!("uart {}", size_of_val(&f));
    }
}

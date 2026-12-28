//! Real dispatch, coalesced completions, contention, waits and recovery.
use cdm::{Builder, Command, Dmi};
use qcom_cdm::{Arbitration, Config, Fifo, Upload};
use qcom_cdm_model::{CdmModel, ModelConfig};
use sim::{DMA_BASE, SimDma};
const WRITE: [u32; 4] = [0x0801_0000, 0x0400_0001, 0x40, 0xcafe_f00d];
fn cfg() -> Config {
    let mut config = Config::new(Arbitration::RoundRobin, 128);
    config.depths = [4; 4];
    config.priority_group = 3;
    config
}
fn world() -> Sim<CdmModel> {
    Sim::new(CdmModel::new(ModelConfig::default()), DMA_BASE)
}
fn buffer(s: &Sim<CdmModel>, len: usize) -> SimDma<CdmModel> {
    let d = s.alloc(len, 64);
    s.with_device(|m, _| m.map(&d));
    d
}
fn inputs(s: &Sim<CdmModel>) -> (Upload<SimDma<CdmModel>>, Upload<SimDma<CdmModel>>, [u32; 5]) {
    let program = Upload::program(buffer(s, 64), &WRITE).unwrap();
    let table = Upload::table(buffer(s, 64), &[1, 2, 3, 4, 5, 6, 7, 8]).unwrap();
    let mut words = [0; 5];
    Builder::new(&mut words)
        .extend(&[
            Command::Indirect(program.span()),
            Command::Dmi {
                mode: Dmi::Double,
                offset: 0x100,
                select: 5,
                source: table.span(),
            },
        ])
        .unwrap();
    (program, table, words)
}

use cdm::{Composite, Interrupt};
use hw::{Bound, BusAddr, DmaBuffer, Mmio, dma::HostDma, time::us};
use qcom_cdm::{Controller, Error, Fault, Invalid, State, Status, Unsupported, Wait, regs};
use qcom_cdm_model::Fault as Injection;
use sim::Sim;
fn inject(s: &Sim<CdmModel>, f: Injection) {
    s.with_device(|m, _| m.inject(f));
}

#[test]
fn rr_selects_contexts_and_retires_prefixes() {
    let s = world();
    let arena = buffer(&s, cfg().bytes().unwrap());
    let mut c = Controller::new(s.mmio(), arena, cfg()).unwrap();
    assert_eq!(s.records().len(), 0);
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.version(), Some(regs::V21));
    assert_eq!(s.mmio().read(regs::CORE_CFG), 0x0031_011f);
    let irq = c.irq_handle();
    let mut tickets = Vec::new();
    for f in Fifo::ALL.into_iter().rev() {
        assert_eq!(s.mmio().read(f.reg(regs::BL_FIFO_CFG)), 4 << 16);
        for tag in 0..3 {
            let t = c.submit(&s, f, &WRITE).unwrap();
            assert_eq!((t.fifo(), t.tag()), (f, tag));
            assert!(!c.completed(t).unwrap());
            tickets.push(t);
        }
        assert_eq!(c.available(f), Ok(0));
        assert_eq!(c.submit(&s, f, &WRITE), Err(Invalid::Full(f as u8).into()));
    }
    s.advance(us(240));
    let writes = s.with_device(|m, _| m.take_writes());
    assert_eq!(writes.len(), 12);
    for (i, w) in writes.iter().enumerate() {
        assert_eq!(
            (w.fifo, w.addr, w.value),
            (Fifo::ALL[i % 4], 0x10040, 0xcafe_f00d)
        );
    }
    assert!(s.irq_asserted());
    let snap = irq.take_irq().unwrap();
    assert!(!s.irq_asserted());
    assert_eq!(snap.tag(Fifo::F3), Some(2));
    assert_eq!(c.on_irq(&s, snap).unwrap().0, [3; 4]);
    assert_eq!(c.on_irq(&s, snap).unwrap().0, [0; 4]);
    assert!(c.idle());
    for t in tickets {
        assert!(c.completed(t).unwrap());
    }
    for _ in 0..3 {
        for f in Fifo::ALL {
            for _ in 0..3 {
                c.submit(&s, f, &WRITE).unwrap();
            }
        }
        s.run(c.drain(&s)).unwrap();
    }
    let t = c.submit(&s, Fifo::F1, &WRITE).unwrap();
    assert_eq!((t.tag(), t.serial()), (0, 13));
    s.run(c.wait(&s, t)).unwrap();
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(c.into_buffers().len(), 2048);
}

#[test]
fn priority_uploads_and_per_context_bases() {
    let s = world();
    let mut config = cfg();
    config.arbitration = Arbitration::Priority {
        implicit_wait: true,
    };
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), config).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.mmio().read(regs::CORE_CFG), 0x0032_011f);
    let (program, table, words) = inputs(&s);
    let t = c
        .submit_with(&s, Fifo::F3, &words, &[&program, &table], true)
        .unwrap();
    let mut other = WRITE;
    other[0] = 0x0802_0000;
    c.submit(&s, Fifo::F1, &other).unwrap();
    s.run(c.wait(&s, t)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.target(0x10040), Some(WRITE[3]));
        assert_eq!(m.target(0x20040), Some(WRITE[3]));
        let writes = m.take_writes();
        assert_eq!(writes[0].fifo, Fifo::F1);
        assert_eq!(writes[1].fifo, Fifo::F3);
        let tables = m.take_tables();
        assert_eq!(tables.len(), 1);
        assert_eq!(
            (tables[0].addr, tables[0].mode, tables[0].select),
            (0x10100, Dmi::Double, 5)
        );
        assert_eq!(tables[0].data, [1, 2, 3, 4, 5, 6, 7, 8]);
    });
    assert_eq!(c.diagnosis().unwrap().last, [0x10040, WRITE[3]]);
    assert_eq!(program.into_buffers().len(), 64);
    assert_eq!(table.into_buffers().len(), 64);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn event_and_composite_wait_do_not_replay_already_issued_writes() {
    let s = world();
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    let mut ram = [0; 30];
    let mut b = Builder::new(&mut ram);
    b.extend(&[
        Command::Composite {
            op: Composite::Clear,
            id: 0,
            masks: [1, 1],
        },
        Command::Continuous {
            offset: 8,
            values: &[7, 8],
        },
        Command::Wait {
            id: 2,
            mask: 3,
            inline: true,
            offset: 4,
            data: 0xc5,
        },
        Command::Composite {
            op: Composite::PrefetchDisable,
            id: 4,
            masks: [1, 1],
        },
        Command::Performance(2),
    ])
    .unwrap();
    s.with_device(|m, _| m.composite(0x1_0000_0001));
    let t = c.submit(&s, Fifo::F0, b.finish()).unwrap();
    let other = c.submit(&s, Fifo::F1, &WRITE).unwrap();
    s.run(c.wait(&s, other)).unwrap();
    assert!(!c.completed(t).unwrap());
    assert_eq!(c.diagnosis().unwrap().waits[0], 0x203);
    s.with_device(|m, _| m.signal(3));
    s.advance(us(100));
    assert!(!c.completed(t).unwrap());
    assert_eq!(s.with_device(|m, _| m.target(4)), Some(0xc5));
    assert_eq!(c.diagnosis().unwrap().waits[0], 0x8000_0400);
    s.with_device(|m, _| m.composite(1));
    s.advance(us(40));
    assert!(!s.irq_asserted());
    s.with_device(|m, _| m.composite(1 << 32));
    s.run(c.wait(&s, t)).unwrap();
    assert_eq!(s.with_device(|m, _| m.take_writes().len()), 4);
    assert_eq!(s.mmio().read(regs::PERF_MON_CTRL), 2);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn full_ring_waits_and_timeout_keeps_ownership() {
    let s = world();
    let mut config = cfg();
    config.timeouts.list = Bound::new(us(70), us(10));
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), config).unwrap();
    s.run(c.start(&s)).unwrap();
    inject(&s, Injection::Stall);
    let f = Fifo::F2;
    let t = c.submit(&s, f, &WRITE).unwrap();
    c.submit(&s, f, &WRITE).unwrap();
    c.submit(&s, f, &WRITE).unwrap();
    assert!(matches!(
        s.run(c.wait_space(&s, f)),
        Err(Error::Timeout {
            waiting_for: Wait::Space,
            ..
        })
    ));
    assert!(matches!(
        s.run(c.wait(&s, t)),
        Err(Error::Timeout {
            waiting_for: Wait::Ticket,
            ..
        })
    ));
    assert_eq!(c.outstanding(f), 3);
    inject(&s, Injection::Recover);
    s.run(c.wait_space(&s, f)).unwrap();
    assert!(c.completed(t).unwrap());
    s.run(c.drain(&s)).unwrap();
    assert_eq!(c.available(f), Ok(3));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn ahb_fault_requires_reset_and_invalidates_earlier_tickets() {
    let s = world();
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    inject(&s, Injection::Ahb(0x10040));
    let t = c.submit(&s, Fifo::F3, &WRITE).unwrap();
    assert_eq!(
        s.run(c.wait(&s, t)),
        Err(Fault::Interrupt {
            fifo: 3,
            status: Status::AHB.0
        }
        .into())
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.diagnosis().unwrap().error, [0x10040, WRITE[3]]);
    assert_eq!(s.mmio().read(regs::CORE_EN), 3);
    assert_eq!(c.outstanding(Fifo::F3), 1);
    inject(&s, Injection::Recover);
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.completed(t), Err(Invalid::Ticket.into()));
    assert!(c.idle());
    inject(&s, Injection::Tag(Fifo::F2, 8));
    assert_eq!(c.poll(&s), Err(Fault::Tag { fifo: 2, tag: 8 }.into()));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn bad_fetch_and_software_corruption() {
    let s = world();
    let d = buffer(&s, 2048);
    let addr = d.bus_addr();
    let mut c = Controller::new(s.mmio(), d, cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    c.submit(&s, Fifo::F0, &WRITE).unwrap();
    s.with_bus(|bus| bus.write_u32_le(addr, 0xff00_0000));
    assert_eq!(
        s.run(c.drain(&s)),
        Err(Fault::Interrupt {
            fifo: 0,
            status: Status::INVALID.0
        }
        .into())
    );
    assert_eq!(c.diagnosis().unwrap().invalid, [addr.0 as u32, 0xff00_0000]);
    s.run(c.recover(&s)).unwrap();
    s.with_device(|m, _| m.unmap_all());
    c.submit(&s, Fifo::F0, &WRITE).unwrap();
    assert_eq!(
        s.run(c.drain(&s)),
        Err(Fault::Interrupt {
            fifo: 0,
            status: Status::AHB.0
        }
        .into())
    );
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn all_ones_payload_and_removal() {
    let s = world();
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    let mut p = WRITE;
    p[3] = u32::MAX;
    c.submit(&s, Fifo::F0, &p).unwrap();
    s.run(c.drain(&s)).unwrap();
    assert_eq!(c.diagnosis().unwrap().last[1], u32::MAX);
    for f in Fifo::ALL {
        inject(&s, Injection::Tag(f, u8::MAX));
    }
    let irq = c.irq_handle().take_irq().unwrap();
    for f in Fifo::ALL {
        assert_eq!(irq.tag(f), Some(u8::MAX));
    }
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(c.submit(&s, Fifo::F0, &p), Err(Error::Gone));
    assert_eq!(s.run(c.recover(&s)), Err(Error::Gone));
}

#[test]
fn wrong_revision_stall_readback_and_cancelled_recovery() {
    let s = Sim::new(
        CdmModel::new(ModelConfig {
            version: 0x2000_0000,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), cfg()).unwrap();
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Version(0x2000_0000).into())
    );
    assert_eq!(s.with_device(|m, _| m.resets()), 0);
    let s = world();
    let mut config = cfg();
    config.timeouts.reset = Bound::new(us(250), us(25));
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), config).unwrap();
    inject(&s, Injection::StuckReset);
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    inject(&s, Injection::Recover);
    inject(&s, Injection::Discard);
    assert_eq!(
        s.run(c.recover(&s)),
        Err(Fault::Readback(regs::CORE_CFG.offset).into())
    );
    inject(&s, Injection::Recover);
    assert!(s.run_within(us(10), c.recover(&s)).is_none());
    assert_eq!(c.state(), State::Resetting);
    s.run(c.recover(&s)).unwrap();
    c.submit(&s, Fifo::F0, &WRITE).unwrap();
    s.run(c.stop(&s)).unwrap();
    assert!(c.idle());
}

#[test]
fn validate_all_inputs_before_publication() {
    let s = world();
    let mut config = cfg();
    config.depths[3] = 0;
    assert!(
        Controller::new(
            s.mmio(),
            HostDma::new([0; 2048], BusAddr(0xffff_fffc)),
            config
        )
        .is_err()
    );
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), config).unwrap();
    s.run(c.start(&s)).unwrap();
    let (program, table, words) = inputs(&s);
    assert_eq!(
        c.submit(&s, Fifo::F3, &WRITE),
        Err(Invalid::Disabled(3).into())
    );
    assert_eq!(
        c.submit(&s, Fifo::F0, &words),
        Err(Invalid::Reference.into())
    );
    assert_eq!(
        c.submit_with(&s, Fifo::F0, &words, &[&table, &table], true),
        Err(Invalid::Reference.into())
    );
    assert_eq!(
        c.submit_with(&s, Fifo::F0, &words, &[&program], true),
        Err(Invalid::Reference.into())
    );
    assert_eq!(c.submit(&s, Fifo::F0, &[0; 31]), Err(Invalid::Slot.into()));
    assert_eq!(
        c.submit(&s, Fifo::F0, &[0x0400_0001]),
        Err(Invalid::Command.into())
    );
    assert_eq!(
        c.submit(&s, Fifo::F0, &Interrupt::Shared(22).words().unwrap()),
        Err(Unsupported::Inline.into())
    );
    assert!(matches!(
        Upload::program(buffer(&s, 64), &words),
        Err(Error::Unsupported(Unsupported::Nested))
    ));
    assert!(c.idle());
    assert_eq!(s.with_device(|m, _| m.take_writes()), []);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn device_translation_denies_registered_command_list() {
    let s = world();
    let mut c = Controller::new(s.mmio(), buffer(&s, 2048), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_bus(|b| b.set_dma_route(|_, _| None));
    let ticket = c.submit(&s, Fifo::F0, &WRITE).unwrap();
    assert_eq!(
        s.run(c.wait(&s, ticket)),
        Err(Fault::Interrupt {
            fifo: 0,
            status: Status::AHB.0
        }
        .into())
    );
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.diagnosis().unwrap().error[0], DMA_BASE.0 as u32);
    assert_eq!(c.outstanding(Fifo::F0), 1);
    s.with_device(|m, _| assert_eq!(m.take_writes().len(), 0));
    s.run(c.recover(&s)).unwrap();
    s.with_bus(sim::Bus::clear_dma_route);
    assert_eq!(c.completed(ticket), Err(Invalid::Ticket.into()));
    let ticket = c.submit(&s, Fifo::F0, &WRITE).unwrap();
    s.run(c.wait(&s, ticket)).unwrap();
    s.with_device(|m, _| assert_eq!(m.take_writes().len(), 1));
    s.run(c.stop(&s)).unwrap();
}

/// The phone's `cam-rt-cdm2_2` nodes: one context of 64 entries.
#[test]
fn revision_2_2_waits_for_the_pause() {
    let world = |version| {
        Sim::new(
            CdmModel::new(ModelConfig {
                version,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        )
    };
    let mut config = Config::new(
        Arbitration::Priority {
            implicit_wait: false,
        },
        128,
    );
    config.depths = [64, 0, 0, 0];
    for (version, unpaused) in [(regs::V22, false), (regs::V22, true), (regs::V21, false)] {
        let s = world(version);
        if unpaused {
            inject(&s, Injection::Unpaused);
        }
        let arena = buffer(&s, config.bytes().unwrap());
        let mut c = Controller::new(s.mmio(), arena, config).unwrap();
        s.run(c.start(&s)).unwrap();
        assert_eq!(c.version(), Some(version));
        assert_eq!(s.mmio().read(regs::CORE_CFG), 0x11f);
        let paused = s.with_device(|m, _| m.pauses());
        assert_eq!(paused, usize::from(version == regs::V22 && !unpaused));
        let t = c.submit(&s, Fifo::F0, &WRITE).unwrap();
        s.run(c.wait(&s, t)).unwrap();
        assert_eq!(
            c.submit(&s, Fifo::F1, &WRITE),
            Err(Invalid::Disabled(1).into())
        );
        inject(&s, Injection::Stall);
        c.submit(&s, Fifo::F0, &WRITE).unwrap();
        s.run(c.recover(&s)).unwrap();
        inject(&s, Injection::Recover);
        assert!(c.idle());
        let t = c.submit(&s, Fifo::F0, &WRITE).unwrap();
        s.run(c.wait(&s, t)).unwrap();
        s.run(c.stop(&s)).unwrap();
        assert_eq!(s.with_device(|m, _| m.resets()), 3);
    }
}

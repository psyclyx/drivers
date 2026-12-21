//! Enrollment checks, DMA ownership, error reporting and timeouts.
use google_lwis::{Block, Config, Guard, Register, Width};
use google_lwis_model::{BANKS, ID, LwisModel, ModelConfig, SIZE};
use sim::DMA_BASE;
const OWNER: u16 = 0x15;
fn world() -> Sim<LwisModel> {
    Sim::new(LwisModel::new(ModelConfig::default()), DMA_BASE)
}
fn block<M>(m: M) -> Block<M> {
    Block::new(
        m,
        SIZE,
        Width::W32,
        Guard::Probe {
            offset: 0,
            mask: u32::MAX.into(),
            expected: ID.into(),
        },
    )
}
fn cfg() -> Config<'static> {
    Config::new(OWNER, &BANKS)
}
const fn reg(offset: usize) -> Register {
    Register::dword(0, offset)
}

use google_lwis::{
    Buffer, Check, Controller, Direction, Entry, Error, Invalid, Response, Snapshot, Span, Wait,
};
use google_lwis_model::{ADDRESS, DATA, DONE, Fault as Injection, GO, LENGTH};
use hw::{
    BusAddr, DmaBuffer,
    time::{ms, us},
};
use lwis::EventId;
use sim::Sim;

#[test]
fn address_checks_cover_last_byte_and_capacity() {
    let ok = Span::new(BusAddr(u64::MAX - 15), 16, 8, 8).unwrap();
    assert_eq!(ok.address().0, u64::MAX - 7);
    assert_eq!(ok.offset(), 8);
    assert_eq!(ok.bytes(), 8);
    for (base, capacity, offset, len) in [
        (0, 0, 0, 1),
        (0, 8, 1, 0),
        (0, 3, 3, 1),
        (u64::MAX, 2, 0, 2),
        (0, usize::MAX, usize::MAX, 1),
    ] {
        assert_eq!(
            Span::new(BusAddr(base), capacity, offset, len),
            Err(Invalid::Span.into())
        );
    }
    let invalid = hw::dma::HostDma::new([0; 4], BusAddr(u64::MAX - 1));
    assert_eq!(
        Buffer::new(invalid, Direction::ToDevice).err(),
        Some(Invalid::Span.into())
    );
}

#[test]
fn exclusive_mapping_and_direction_limits() {
    let s = world();
    for dir in [
        Direction::ToDevice,
        Direction::FromDevice,
        Direction::Bidirectional,
    ] {
        let d = s.alloc(64, 32);
        let base = d.bus_addr();
        let mut b = Buffer::new(d, dir).unwrap();
        assert_eq!(b.direction(), dir);
        assert_eq!(b.complete(&s), Err(Invalid::Ownership.into()));
        assert_eq!(b.publish(&s, 50, 20), Err(Invalid::Span.into()));
        let mut bytes = [0; 4];
        if dir == Direction::FromDevice {
            assert_eq!(b.write(&s, 4, &[5; 4]), Err(Invalid::Ownership.into()));
        } else {
            b.write(&s, 4, &[5; 4]).unwrap();
        }
        let span = b.publish(&s, 4, 4).unwrap();
        assert_eq!(b.active(), Some(span));
        assert_eq!(span.address(), base.offset(4));
        assert_eq!(b.publish(&s, 8, 4), Err(Invalid::Ownership.into()));
        assert_eq!(b.write(&s, 8, &[5; 4]), Err(Invalid::Ownership.into()));
        assert_eq!(b.read(&s, 8, &mut bytes), Err(Invalid::Ownership.into()));
        if dir != Direction::ToDevice {
            s.with_bus(|bus| bus.write(span.address(), &[6; 4]));
        }
        assert_eq!(b.complete(&s), Ok(span));
        if dir == Direction::ToDevice {
            assert_eq!(b.read(&s, 4, &mut bytes), Err(Invalid::Ownership.into()));
        } else {
            b.read(&s, 4, &mut bytes).unwrap();
            assert_eq!(bytes, [6; 4]);
        }
        assert_eq!(b.into_buffers().bus_addr(), base);
    }
}

#[test]
fn write_target_validation_precedes_register_and_memory_updates() {
    let s = world();
    let mut c = Controller::new([block(s.mmio())], &mut [], Config::new(0, &[])).unwrap();
    c.start(&s).unwrap();
    let mut buffers = [
        Buffer::new(s.alloc(16, 8), Direction::Bidirectional).unwrap(),
        Buffer::new(s.alloc(16, 8), Direction::FromDevice).unwrap(),
    ];
    let mut out = Response::empty();
    s.clear_trace();
    for (index, offset, e) in [
        (0, 16, Invalid::Span),
        (1, 0, Invalid::Ownership),
        (2, 0, Invalid::Buffer(2)),
    ] {
        let script = [
            Entry::WriteBuffer {
                index: 0,
                offset: 0,
                data: &[0x55; 8],
            },
            Entry::Write(reg(DATA), 5),
            Entry::WriteBuffer {
                index,
                offset,
                data: &[0xff],
            },
        ];
        assert_eq!(
            s.run(c.execute_with(&s, &script, &mut out, &mut buffers)),
            Err(e.into())
        );
        assert_eq!(s.records().len(), 0);
    }
}

#[test]
fn unmapped_program_bus_error_and_stalled_target() {
    let s = world();
    let mut bits = [0; 5];
    let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
    c.start(&s).unwrap();
    let id = EventId::irq(OWNER, 1);
    c.set_enabled(&s, id, true).unwrap();
    let entries = [
        Entry::Write(reg(ADDRESS), 4),
        Entry::Write(reg(LENGTH), 8),
        Entry::Write(reg(GO), 1),
        Entry::Poll {
            check: Check::new(reg(DONE), 2, 2),
            timeout: us(100),
            short: true,
        },
    ];
    s.run(c.execute(&s, &entries, &mut Response::empty()))
        .unwrap();
    assert!(s.irq_asserted());
    let n = c
        .poll(&s, 0, &mut [Snapshot::EMPTY])
        .unwrap()
        .next()
        .unwrap();
    assert_eq!(n.id, id);
    assert!(n.critical);
    s.with_device(|m, _| m.inject(Injection::Stall));
    let err = s
        .run_within(ms(2), c.execute(&s, &entries, &mut Response::empty()))
        .unwrap()
        .unwrap_err();
    assert!(matches!(
        err,
        Error::Timeout {
            waiting_for: Wait::Poll(3),
            ..
        }
    ));
}

#[test]
fn address_present_but_permission_missing_reports_a_bus_error() {
    for deny in [sim::DmaAccess::Read, sim::DmaAccess::Write] {
        let s = world();
        let mut bits = [0; 5];
        let mut c = Controller::new([block(s.mmio())], &mut bits, cfg()).unwrap();
        c.start(&s).unwrap();
        let id = EventId::irq(OWNER, 1);
        c.set_enabled(&s, id, true).unwrap();
        let dma = s.alloc(32, 32);
        let address = dma.bus_addr().0;
        s.with_device(|m, _| m.map(&dma));
        s.with_bus(|bus| bus.set_dma_route(move |r, op| (op != deny).then_some(r)));
        let entries = [
            Entry::Write(reg(ADDRESS), address & 0xffff_ffff),
            Entry::Write(reg(ADDRESS + 4), address >> 32),
            Entry::Write(reg(LENGTH), 8),
            Entry::Write(reg(GO), 1),
            Entry::Poll {
                check: Check::new(reg(DONE), 2, 2),
                timeout: us(100),
                short: true,
            },
        ];
        s.run(c.execute(&s, &entries, &mut Response::empty()))
            .unwrap();
        let notice = c
            .poll(&s, 0, &mut [Snapshot::EMPTY])
            .unwrap()
            .next()
            .unwrap();
        assert_eq!(notice.id, id);
        assert!(notice.critical);
        assert_eq!(dma.read_u8(0), 0);
    }
}

//! Device ownership, IRQ delivery, timeouts and reset.
mod common;
use blit::{Address, Engine, Storage};
use common::*;
use exynos_gdc::{
    Controller, Error, Fault, Invalid, Revision, State, Unsupported, Wait, regs as r,
};
use exynos_gdc_model::Fault as Inject;
use hw::{BusAddr, DmaBuffer, dma::HostDma, time::us};
use pablo_cmdq::{self as q, Masks};

#[test]
fn every_revision_and_transport() {
    for revision in REV {
        for dma in [false, true] {
            if dma && revision.loader().is_none() {
                continue;
            }
            let s = world_with(revision);
            let mut c = host(&s, revision, dma);
            let data: Vec<u8> = (0_u32..6144).map(|n| n as u8).collect();
            c.buffers().write(Address::base(0), &data).unwrap();
            let ticket = c.submit(&s, job()).unwrap();
            assert!(c.active(ticket));
            assert_eq!(c.buffers().busy(), 3);
            assert_eq!(
                c.submit(&s, job()),
                Err(Invalid::Buffer(blit::Error::Busy).into())
            );
            assert_eq!(
                c.buffers().read(Address::base(1), &mut [0]),
                Err(blit::Error::Busy)
            );
            let done = s.run(c.wait(&s)).unwrap();
            assert_eq!(done.ticket, ticket);
            assert_eq!(done.id, 123);
            assert_eq!(done.events.pipeline & q::regs::C_LOADER_END != 0, dma);
            assert_eq!(done.events, c.events());
            assert!(!c.active(ticket));
            let mut bytes = vec![0; 6144];
            c.buffers().read(Address::base(1), &mut bytes).unwrap();
            assert_eq!(bytes, data);
            s.with_device(|m, _| {
                assert_eq!(m.error(), None);
                assert_eq!(
                    usize::from(m.done()[0].headers) * 80,
                    if dma {
                        job().loader_bytes(revision).unwrap()
                    } else {
                        0
                    }
                );
                assert_eq!(m.word(r::YUV_FORMAT), 0x61);
                assert_eq!(m.word(r::READ_UV), 0);
                assert_eq!(m.word(r::WRITE), 1);
            });
            s.run(c.stop(&s)).unwrap();
            assert_eq!(c.state(), State::Stopped);
            let ([a, b], loader) = c.into_buffers();
            assert_ne!(a.bus_addr(), b.bus_addr());
            assert_eq!(loader.is_some(), dma);
        }
    }
}
#[test]
fn top_half_holds_the_lease_until_frame_end() {
    let s = world();
    let mut c = bring_up(&s);
    let irq = c.irq_handle();
    assert_eq!(irq.take_irq(), Ok(None));
    let ticket = c.submit(&s, job()).unwrap();
    s.advance(us(1));
    let start = irq.take_irq().unwrap().unwrap();
    assert_ne!(start.events.pipeline & 1, 0);
    assert_eq!(c.on_irq(&s, start), Ok(None));
    assert!(c.active(ticket));
    s.advance(us(60));
    let end = irq.take_irq().unwrap().unwrap();
    assert_eq!(c.on_irq(&s, end).unwrap().unwrap().ticket, ticket);
    assert_eq!(c.poll(&s), Ok(None));
    assert_eq!(c.buffers().busy(), 0);
}

#[test]
fn timeout_cancel_and_reset_keep_writeback_pinned() {
    let s = world();
    let mut c = bring_up(&s);
    s.with_device(|m, _| m.inject(Inject::Stall));
    let t = c.submit(&s, job()).unwrap();
    assert_eq!(s.run_within(us(9), c.wait(&s)), None);
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert!(c.active(t));
    assert_eq!(s.run_within(us(1), c.stop(&s)), None);
    assert_eq!(c.state(), State::Resetting);
    assert_eq!(c.buffers().busy(), 3);
    s.with_device(|m, _| m.inject(Inject::Reset));
    assert!(s.run(c.recover(&s)).is_err());
    assert_eq!(c.pending(), Some(t));
    s.with_device(|m, _| m.inject(Inject::Recover));
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.buffers().busy(), 0);
    let other = c.submit(&s, job()).unwrap();
    assert_ne!(t, other);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.pending(), None);
}

#[test]
fn a_fault_wins_over_frame_end() {
    let s = world();
    let mut c = bring_up(&s);
    for f in [
        Inject::Loader,
        Inject::Identity(4),
        Inject::Completion(Masks {
            auxiliary: 16,
            ..Masks::default()
        }),
        Inject::Completion(Masks {
            pipeline: 1 << 28,
            ..Masks::default()
        }),
    ] {
        s.with_device(|m, _| m.inject(f));
        let ticket = c.submit(&s, job()).unwrap();
        assert!(matches!(
            s.run(c.wait(&s)),
            Err(Error::Device(Fault::Queue(_)))
        ));
        assert_eq!(c.state(), State::Failed);
        assert_eq!(c.pending(), Some(ticket));
        s.run(c.recover(&s)).unwrap();
        assert_eq!(c.buffers().busy(), 0);
    }
}
#[test]
fn lost_device_and_pending_mapping() {
    let s = world();
    let mut c = bring_up(&s);
    let ticket = c.submit(&s, job()).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert!(c.active(ticket));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(c.submit(&s, job()), Err(Error::Gone));
}
#[test]
fn geometry_alias_and_short_table_fail_before_dma() {
    let s = world();
    let r = Revision::V11;
    let size = job().loader_bytes(r).unwrap();
    let mut c = Controller::new(
        s.mmio(),
        cfg(r),
        allocate::<2>(&s, 6144),
        Some(arena(&s, size - 1)),
    )
    .unwrap();
    s.run(c.start(&s)).unwrap();
    let count = s.records().len();
    assert_eq!(
        c.submit(&s, job()),
        Err(Invalid::Queue(q::Invalid::Space).into())
    );
    let mut invalid = job();
    invalid.source.storage = Storage::one(1);
    assert_eq!(
        c.submit(&s, invalid),
        Err(Invalid::Buffer(blit::Error::Overlap).into())
    );
    invalid.source.width = 95;
    assert_eq!(c.submit(&s, invalid), Err(Invalid::Geometry.into()));
    assert_eq!(c.pending(), None);
    assert_eq!(s.records().len(), count);
}
#[test]
fn wrong_version_and_loader_alias() {
    let s = world();
    let mut c = Controller::new(
        s.mmio(),
        cfg(Revision::V1120),
        allocate::<2>(&s, 6144),
        None,
    )
    .unwrap();
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Version(Revision::V11 as u32).into())
    );
    let area = || HostDma::new([0; 256], BusAddr(0x4000));
    assert!(matches!(
        Controller::new(s.mmio(), cfg(Revision::V1011), [area()], Some((area(), 0))),
        Err(Error::Invalid(Invalid::Buffer(blit::Error::Overlap)))
    ));
    assert!(matches!(
        Controller::new(
            s.mmio(),
            cfg(Revision::V10Evt1),
            allocate::<2>(&s, 64),
            None
        ),
        Err(Error::Invalid(Invalid::Buffer(blit::Error::Mapping)))
    ));
}

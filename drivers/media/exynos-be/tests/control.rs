//! Submission, cancellation, errors and DMA lifetime.
mod common;
use blit::{Address, Engine};
use common::*;
use exynos_be::{
    Block, Controller, Error, Fault, Image, Input, Invalid, Job, Masks, Output, Packing, Stage,
    State, Table, Unsupported, Wait, mcfp, regs::yuvp as r, yuvp,
};
use exynos_be_model::{Fault as Injection, ModelConfig};
use hw::{BusAddr, DmaBuffer, dma::HostDma, time::us};
use pablo_cmdq as q;

fn image(index: u8) -> Image {
    Image::new(index, Packing::Bits8)
}
fn copy() -> yuvp::Frame {
    yuvp::Frame::new(square(), Input::Memory(image(0)), Output::Memory(image(1)))
}
fn work(frame: &yuvp::Frame) -> Job<'_> {
    Job::new(0xffff, Stage::Yuvp(frame))
}

#[test]
fn both_transports_own_the_same_planes_and_reuse_wrapping_ids() {
    for dma in [false, true] {
        let s = world(Block::Yuvp);
        let mut c = host::<2>(&s, 512, dma);
        let frame = copy();
        let job = work(&frame);
        for value in [0x6a, 0xa6] {
            c.buffers().write(Address::base(0), &[value; 512]).unwrap();
            let ticket = c.submit(&s, job).unwrap();
            assert_eq!(c.pending(), Some(ticket));
            assert_eq!(c.buffers().busy(), 3);
            assert_eq!(
                c.submit(&s, job),
                Err(Invalid::Buffer(blit::Error::Busy).into())
            );
            assert_eq!(
                c.buffers().read(Address::base(1), &mut [0]),
                Err(blit::Error::Busy)
            );
            let done = finish(&s, &mut c);
            assert_eq!(done.id, 0xffff);
            assert_eq!(done.ticket, ticket);
            assert_eq!(done.events, c.events());
            assert!(done.events.started && done.events.ended);
            assert_eq!(
                done.events.observed.pipeline & q::regs::C_LOADER_END != 0,
                dma
            );
            assert!(!c.active(ticket));
            assert_eq!(read(&mut c, 1, 0, 512), vec![value; 512]);
            let headers = s.with_device(|m, _| m.done().last().unwrap().headers);
            assert_eq!(
                usize::from(headers) * 80,
                if dma { job.loader_bytes().unwrap() } else { 0 }
            );
        }
        s.run(c.stop(&s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
        let ([a, b], loader) = c.into_buffers();
        assert_ne!(a.bus_addr(), b.bus_addr());
        assert_eq!(loader.is_some(), dma);
    }
}

#[test]
fn no_command_or_sync_for_invalid_mappings_tables_or_modes() {
    let s = world(Block::Yuvp);
    let frame = copy();
    let job = work(&frame);
    let bytes = job.loader_bytes().unwrap();
    let mut c = Controller::new(
        s.mmio(),
        cfg(Block::Yuvp),
        allocate::<2>(&s, 512),
        Some(arena(&s, bytes - 1)),
    )
    .unwrap();
    assert_eq!(c.submit(&s, job), Err(Invalid::State.into()));
    s.run(c.start(&s)).unwrap();
    let before = s.records().len();
    assert_eq!(
        c.submit(&s, job),
        Err(Invalid::Queue(q::Invalid::Space).into())
    );
    let collision = yuvp::Frame {
        output: Output::Memory(image(0)),
        ..frame
    };
    assert_eq!(
        c.submit(&s, work(&collision)),
        Err(Invalid::Buffer(blit::Error::Overlap).into())
    );
    let wide = yuvp::Frame {
        input: Input::Memory(Image::new(0, Packing::Packed12)),
        ..frame
    };
    assert_eq!(c.submit(&s, work(&wide)), Err(Unsupported::Format.into()));
    let other = mcfp::Frame::new(square(), Input::Live);
    assert_eq!(
        c.submit(&s, Job::new(0, Stage::Mcfp(&other))),
        Err(Invalid::Block.into())
    );
    for start in [
        0,
        0x400,
        q::regs::CMDQ_ENABLE.offset,
        0x1600,
        0x1850,
        0x3002,
        usize::MAX,
    ] {
        let table = Table { start, words: &[1] };
        assert_eq!(
            c.submit(
                &s,
                Job {
                    tables: &[table],
                    ..job
                }
            ),
            Err(Invalid::Tuning(start).into())
        );
    }
    assert_eq!(c.pending(), None);
    assert_eq!(s.records().len(), before);
}

#[test]
fn loading_exactly_fits_and_applies_tuning_in_order() {
    let s = world(Block::Yuvp);
    let frame = copy();
    let job = Job {
        tables: &[
            Table {
                start: r::NR_BYPASS.offset,
                words: &[0, 0x55],
            },
            Table {
                start: r::NR_BYPASS.offset + 4,
                words: &[0x33],
            },
        ],
        ..work(&frame)
    };
    let bytes = job.loader_bytes().unwrap();
    let mut c = Controller::new(
        s.mmio(),
        cfg(Block::Yuvp),
        allocate::<2>(&s, 512),
        Some(arena(&s, bytes)),
    )
    .unwrap();
    s.run(c.start(&s)).unwrap();
    render(&s, &mut c, job);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::NR_BYPASS), 0);
        assert_eq!(m.word(r::NR_BYPASS.at(1, 4)), 0x33);
    });
}

#[test]
fn missing_fifo_credit_timeout_and_cancel_keep_dma_busy() {
    let s = world(Block::Yuvp);
    let mut c = host::<2>(&s, 512, true);
    let frame = yuvp::Frame {
        input: Input::Live,
        ..copy()
    };
    let ticket = c.submit(&s, work(&frame)).unwrap();
    assert_eq!(s.run_within(us(5), c.wait(&s)), None);
    assert!(matches!(
        s.run(c.wait(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    assert_eq!(c.buffers().busy(), 2);
    assert_eq!(s.run_within(us(1), c.stop(&s)), None);
    assert_eq!(c.state(), State::Resetting);
    s.with_device(|m, _| m.inject(Injection::Reset));
    assert!(matches!(
        s.run(c.recover(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    assert_eq!(c.pending(), Some(ticket));
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.recover(&s)).unwrap();
    assert!(!c.active(ticket));
    feed(&s, square(), 41);
    let done = render(&s, &mut c, work(&frame));
    assert_ne!(done.ticket, ticket);
    assert_eq!(read(&mut c, 1, 0, 16), [41; 16]);
}

#[test]
fn reset_required_after_fault_even_if_frame_end_arrived() {
    let s = world(Block::Yuvp);
    let mut c = host::<2>(&s, 512, true);
    for fault in [
        Injection::Loader,
        Injection::Identity(111),
        Injection::Completion(Masks {
            auxiliary: 1 << 6,
            ..Masks::default()
        }),
        Injection::Completion(Masks {
            pipeline: 1 << 28,
            ..Masks::default()
        }),
        Injection::Completion(Masks {
            command: 4,
            ..Masks::default()
        }),
    ] {
        s.with_device(|m, _| m.inject(fault));
        let ticket = c.submit(&s, work(&copy())).unwrap();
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
fn wrong_identity_unreachable_dma_and_loader_overlap() {
    let mut wrong = ModelConfig::new(Block::Rgbp);
    wrong.queue.version ^= 1;
    let s = world_with(wrong);
    let mut c = Controller::new(s.mmio(), cfg(Block::Rgbp), allocate::<0>(&s, 0), None).unwrap();
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Version(wrong.queue.version).into())
    );
    let buf = |at| HostDma::new([0; 512], BusAddr(at));
    assert!(matches!(
        Controller::new(
            s.mmio(),
            cfg(Block::Yuvp),
            [buf(0x4100)],
            Some((buf(0x4000), 0))
        ),
        Err(Error::Invalid(Invalid::Buffer(blit::Error::Overlap)))
    ));
    assert!(matches!(
        Controller::new(s.mmio(), cfg(Block::Mcfp), [buf(0xffff_fff0)], None),
        Err(Error::Invalid(Invalid::Buffer(blit::Error::Mapping)))
    ));
}

#[test]
fn dropped_dimension_fails_in_model_and_removal_never_reclaims_a_writer() {
    let s = world(Block::Yuvp);
    let mut c = host::<2>(&s, 512, false);
    s.with_device(|m, _| m.inject(Injection::Discard(r::SIZE)));
    let frame = copy();
    let ticket = c.submit(&s, work(&frame)).unwrap();
    assert!(matches!(s.run(c.wait(&s)), Err(Error::Device(_))));
    assert!(c.active(ticket));
    s.with_device(|m, _| {
        assert_eq!(m.error(), Some(exynos_be_model::Error::Geometry));
        m.inject(Injection::Recover);
    });
    s.run(c.recover(&s)).unwrap();
    let other = c.submit(&s, work(&frame)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(c.submit(&s, work(&frame)), Err(Error::Gone));
    assert!(c.active(other));
}

#[test]
fn empty_pool_rejects_unpublished_memory_routes() {
    let s = world(Block::Yuvp);
    let mut c = host::<0>(&s, 0, false);
    assert_eq!(
        c.submit(&s, work(&copy())),
        Err(Invalid::Buffer(blit::Error::Index).into())
    );
    let live = yuvp::Frame::new(square(), Input::Live, Output::Live);
    feed(&s, square(), 11);
    render(&s, &mut c, work(&live));
}

//! The source keeps running while the native writer changes mappings.
mod common;

use common::{BANKS, FINISH, FIRST, IMAGE, Storage, image, world};
use google_lwis::{
    Buffer, Direction, Entry, Error, Fault, Invalid, Snapshot, Wait,
    zuma::capture::{
        Channel, Completion, Frame, Layout, Packing, Raw10, State, Stream, Surface, regs,
    },
};
use google_lwis_model::capture::{Core, Fault as Inject, abort};
use hw::{
    BusAddr,
    dma::HostDma,
    time::{ms, us},
};
use probe::Record;
use proptest::prelude::*;
use sim::{Sim, SimDma, SimMmio};

type Writer<'a> = Stream<'a, SimMmio<Core>, SimDma<Core>>;
const LINK: u8 = 3;

fn mode(packing: Packing) -> Raw10 {
    Raw10::new(LINK, 16, 4, packing).unwrap()
}

fn run<'a>(s: &Sim<Core>, storage: &'a mut Storage, packing: Packing) -> Writer<'a> {
    let mut c = storage.stream(s, s.mmio()).unwrap();
    c.start(s).unwrap();
    s.run(c.prepare_raw10(s, ms(1))).unwrap();
    submit(s, &mut c, packing);
    c
}

fn submit(s: &Sim<Core>, c: &mut Writer<'_>, packing: Packing) {
    c.submit_raw10(s, mode(packing), &mut [Entry::Ignore; Raw10::ENTRIES])
        .unwrap();
    assert_eq!(c.pending(), 1);
    assert_eq!(c.state(), State::Active);
}

fn offer(s: &Sim<Core>, base: u8) {
    let rows = core::array::from_fn::<_, 4, _>(|y| [base + y as u8; 20]);
    s.with_device(|d, _| d.image(LINK, rows.each_ref().map(<[u8; 20]>::as_slice)));
}

fn frame(s: &Sim<Core>, c: &mut Writer<'_>, base: u8) -> Frame {
    offer(s, base);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    let Completion::Frame(ticket) = s.run(c.finish(s, &mut scratch, FINISH)).unwrap() else {
        panic!()
    };
    ticket
}

fn destination(s: &Sim<Core>) -> u64 {
    s.with_device(|d, _| {
        let lo = d.word(regs::LOCH_WDMA_BASE_LSB.offset);
        let hi = d.word(regs::LOCH_WDMA_BASE_MSB.offset);
        (u64::from(hi) << 32) | u64::from(lo)
    })
}

#[test]
fn successive_nonzero_images_rotate_without_reprogramming_the_live_link() {
    for packing in [Packing::Packed, Packing::Lsb16] {
        let s = world();
        let mut storage = Storage::new();
        let mut c = run(&s, &mut storage, packing);
        let first = destination(&s);
        let mut previous = None;
        for n in 0..6 {
            let base = n * 23 + 7;
            let last = n == 5;
            if last {
                c.drain().unwrap();
            }
            let start = s.records().len();
            let active = destination(&s);
            assert_eq!(active == first, n % 2 == 0);
            let ticket = frame(&s, &mut c, base);
            assert_eq!(ticket.serial(), u64::from(n) + 1);
            let old = c.channel(ticket).unwrap();
            assert_eq!(old.span().address().0, active);
            assert!(old.status().image_complete());
            assert_eq!(c.pending(), usize::from(!last));
            assert_eq!(s.with_device(|d, _| d.images_stopped()), last);
            if !last {
                let next = destination(&s);
                assert_ne!(active, next);
                let writes: Vec<_> = s.records()[start..]
                    .iter()
                    .filter_map(|item| match item.record {
                        Record::Mmio(io)
                            if io.is_write()
                                && ![regs::WRITE_PROC.offset, regs::CMN.offset]
                                    .contains(&io.offset) =>
                        {
                            Some((io.offset, io.value))
                        }
                        _ => None,
                    })
                    .collect();
                assert_eq!(
                    writes,
                    [
                        (regs::LOCH_WDMA_BASE_LSB.offset, next & 0xffff_ffff),
                        (regs::LOCH_WDMA_BASE_MSB.offset, next >> 32),
                        (regs::LOCH_WDMA_EN.offset, 1),
                        (regs::LOCH_WDMA_CFG_EN.offset, 1),
                    ]
                );
            }
            if let Some(stale) = previous {
                assert_eq!(c.read(&s, stale, 0, &mut [0]), Err(Invalid::Lease.into()));
            }
            for y in 0..4 {
                let mut row = [0; 32];
                c.read(&s, ticket, y * 32, &mut row).unwrap();
                let byte = base + y as u8;
                if packing == Packing::Packed {
                    assert_eq!(row[..20], [byte; 20]);
                    assert_eq!(row[20..], [0; 12]);
                } else {
                    for (x, word) in row.as_chunks::<2>().0.iter().enumerate() {
                        let code = u16::from(byte);
                        assert_eq!(
                            u16::from_le_bytes(*word),
                            code << 2 | ((code >> (2 * (x % 4))) & 3)
                        );
                    }
                }
            }
            assert_eq!(c.stop(&s), Err(Invalid::Ownership.into()));
            c.release(ticket).unwrap();
            assert_eq!(c.release(ticket), Err(Invalid::Lease.into()));
            previous = Some(ticket);
        }
        c.stop(&s).unwrap();
        for buffer in c.into_buffers() {
            assert!(s.with_device(|d, _| d.unmap(&buffer)));
        }
    }
}

#[test]
fn a_held_image_stops_reuse_at_the_second_completion_and_allows_a_restart() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = run(&s, &mut storage, Packing::Packed);
    let a = frame(&s, &mut c, 12);
    assert_eq!(c.state(), State::Active);
    let b = frame(&s, &mut c, 41);
    assert_eq!(c.state(), State::Ready);
    assert_eq!(c.pending(), 0);
    assert!(s.with_device(|d, _| d.images_stopped()));
    let mut scratch = [Entry::Ignore; Raw10::ENTRIES];
    for (ticket, expected) in [(b, 41), (a, 12)] {
        assert_eq!(
            c.submit_raw10(&s, mode(Packing::Packed), &mut scratch),
            Err(Invalid::Ownership.into())
        );
        let mut data = [0; 20];
        c.read(&s, ticket, 32, &mut data).unwrap();
        assert_eq!(data, [expected + 1; 20]);
        c.release(ticket).unwrap();
    }
    submit(&s, &mut c, Packing::Packed);
    c.drain().unwrap();
    let final_frame = frame(&s, &mut c, 93);
    assert_eq!(final_frame.serial(), 3);
    c.release(final_frame).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn exchanging_a_completed_mapping_checks_geometry_and_keeps_its_payload() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = run(&s, &mut storage, Packing::Packed);
    let a = frame(&s, &mut c, 37);
    let layout = Layout::new(0, 0, &[FIRST]).unwrap();
    for surface in [
        Surface { pitch: 64, ..IMAGE },
        Surface { rows: 2, ..IMAGE },
        Surface { offset: 1, ..IMAGE },
    ] {
        let mut bad = image(&s, layout, FIRST, surface);
        assert_eq!(c.exchange(a, &mut bad), Err(Invalid::Span.into()));
        assert_eq!(bad.surface(), surface);
    }
    let mut third = image(&s, layout, FIRST, Surface { offset: 0, ..IMAGE });
    let new_span = third.span();
    let old_span = c.channel(a).unwrap().span();
    c.exchange(a, &mut third).unwrap();
    assert_eq!(third.span(), old_span);
    assert_eq!(c.release(a), Err(Invalid::Lease.into()));
    let b = frame(&s, &mut c, 41);
    assert_eq!(destination(&s), new_span.address().0);
    c.release(b).unwrap();
    c.drain().unwrap();
    let last = frame(&s, &mut c, 45);
    assert_eq!(c.channel(last).unwrap().span(), new_span);
    let old = third.into_buffers();
    let mut data = [0; 20];
    old.read(&s, old_span.offset(), &mut data).unwrap();
    assert_eq!(data, [37; 20]);
    let mut returned =
        Channel::new(FIRST, layout.image_pointer(FIRST).unwrap(), old, IMAGE).unwrap();
    c.exchange(last, &mut returned).unwrap();
    assert_eq!(returned.span(), new_span);
    c.stop(&s).unwrap();
    let third = returned.into_buffers().into_buffers();
    assert!(s.with_device(|d, _| d.unmap(&third)));
}

#[test]
fn rejects_overlapping_spans_before_the_first_register_write() {
    for delta in [0, 32, 96, 128] {
        let s = world();
        let mut storage = Storage::new();
        let (io, layout) = storage.image_io(s.mmio(), [FIRST]).unwrap();
        let pair = [0, delta].map(|offset| {
            let d = HostDma::new([0; 256], BusAddr(0x1_0000_0000 + offset));
            let buffer = Buffer::new(d, Direction::FromDevice).unwrap();
            Channel::new(FIRST, layout.image_pointer(FIRST).unwrap(), buffer, IMAGE).unwrap()
        });
        let result = Stream::new(io, layout, pair);
        assert_eq!(result.is_ok(), delta == 128);
        assert_eq!(s.records(), []);
    }
}

#[test]
fn stale_split_snapshot_cannot_retire_the_new_destination() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = run(&s, &mut storage, Packing::Packed);
    let mut slots = [Snapshot::EMPTY; BANKS];
    let mut old = slots;
    let irq = c.irq_handle().unwrap();
    assert_eq!(
        c.on_irq(&s, irq.take_irq(&mut [])),
        Err(Invalid::Storage.into())
    );
    let stale = irq.take_irq(&mut old);
    offer(&s, 101);
    s.advance(us(30));
    let Some(Completion::Frame(a)) = c.on_irq(&s, irq.take_irq(&mut slots)).unwrap() else {
        panic!()
    };
    c.release(a).unwrap();
    assert_eq!(c.on_irq(&s, stale), Err(Invalid::Lease.into()));
    let irq = c.irq_handle().unwrap();
    assert_eq!(c.on_irq(&s, irq.take_irq(&mut slots)), Ok(None));
    assert_eq!(c.pending(), 1);
    c.drain().unwrap();
    offer(&s, 113);
    s.advance(us(30));
    let Some(Completion::Frame(b)) = c.on_irq(&s, irq.take_irq(&mut slots)).unwrap() else {
        panic!()
    };
    assert_ne!(a, b);
    c.release(b).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn interrupted_setup_and_finish_retry_without_losing_the_drain_request() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = storage.stream(&s, s.mmio()).unwrap();
    c.start(&s).unwrap();
    assert!(s.run_within(us(20), c.prepare_raw10(&s, ms(1))).is_none());
    assert_eq!(c.pending(), 0);
    c.cancel_setup(&s).unwrap();
    s.run(c.prepare_raw10(&s, ms(1))).unwrap();
    submit(&s, &mut c, Packing::Packed);
    let a = frame(&s, &mut c, 39);
    c.release(a).unwrap();
    c.drain().unwrap();
    let address = destination(&s);
    let mut scratch = [Snapshot::EMPTY; BANKS];
    assert!(
        s.run_within(us(20), c.finish(&s, &mut scratch, FINISH))
            .is_none()
    );
    assert!(matches!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Err(Error::Timeout {
            waiting_for: Wait::Capture,
            ..
        })
    ));
    assert_eq!(destination(&s), address);
    assert_eq!(c.pending(), 1);
    assert_eq!(c.stop(&s), Err(Invalid::State.into()));
    let b = frame(&s, &mut c, 44);
    assert_eq!(b.serial(), a.serial() + 1);
    assert_eq!(c.pending(), 0);
    c.release(b).unwrap();
    c.stop(&s).unwrap();
}

#[test]
fn failed_rearm_pins_both_mappings_until_abort_acknowledgement_or_reset() {
    for reset in [false, true] {
        let s = world();
        let mut storage = Storage::new();
        let mut c = run(&s, &mut storage, Packing::Packed);
        offer(&s, 73);
        s.advance(us(30));
        s.with_device(|d, _| d.inject(Inject::Stuck(regs::LOCH_WDMA_BASE_LSB.offset)));
        let mut slots = [Snapshot::EMPTY; BANKS];
        assert!(matches!(
            c.poll(&s, &mut slots),
            Err(Error::Device(Fault::Assertion { .. }))
        ));
        assert_eq!(c.pending(), 2);
        assert_eq!(c.state(), State::Failed);
        assert!(c.stop(&s).is_err());
        if reset {
            s.with_device(|d, _| d.reset());
            c.after_reset(&s).unwrap();
        } else {
            s.with_device(|d, _| d.inject(Inject::Recover));
            c.abort(&s, &[abort(FIRST.bit())]).unwrap();
            assert_eq!(c.poll(&s, &mut slots), Ok(None));
            assert_eq!(c.pending(), 2);
            assert_eq!(
                s.run(c.finish(&s, &mut slots, FINISH)),
                Ok(Completion::Aborted)
            );
            c.stop(&s).unwrap();
        }
        assert_eq!(c.pending(), 0);
        assert!(s.with_device(|d, _| d.images_stopped()));
        c.start(&s).unwrap();
        s.run(c.prepare_raw10(&s, ms(1))).unwrap();
        submit(&s, &mut c, Packing::Packed);
        c.drain().unwrap();
        let next = frame(&s, &mut c, 87);
        c.release(next).unwrap();
        c.stop(&s).unwrap();
    }
}

#[test]
fn ebuf_blocks_a_coincident_dma_done_and_quiescence_preserves_the_prior_ticket() {
    let s = world();
    let mut storage = Storage::new();
    let mut c = run(&s, &mut storage, Packing::Packed);
    let prior = frame(&s, &mut c, 2);
    offer(&s, 27);
    s.advance(us(30));
    s.with_device(|d, _| d.inject(Inject::Full));
    let mut slots = [Snapshot::EMPTY; BANKS];
    assert!(matches!(
        c.poll(&s, &mut slots),
        Err(Error::Device(Fault::Capture { full: true, .. }))
    ));
    assert_eq!(c.pending(), 1);
    c.abort(&s, &[abort(FIRST.bit())]).unwrap();
    assert_eq!(
        s.run(c.finish(&s, &mut slots, FINISH)),
        Ok(Completion::Aborted)
    );
    let mut row = [0; 20];
    c.read(&s, prior, 0, &mut row).unwrap();
    assert_eq!(row, [2; 20]);
    c.release(prior).unwrap();
    c.stop(&s).unwrap();
}

proptest! {
    #[test]
    fn rotating_destinations_keep_both_halves_of_the_dma_address(
        upper in 0u64..(1<<24), low in prop_oneof![any::<u32>(), Just(0xffff_ff40)],
        first in 1u8..100,
    ) {
        let base = (upper << 32) | u64::from(low);
        let s = Sim::new(Core::default(),BusAddr(base));
        let mut storage = Storage::new();
        let mut c = run(&s, &mut storage, Packing::Packed);
        let initial = destination(&s);
        let a = frame(&s, &mut c, first);
        prop_assert_eq!(c.channel(a).unwrap().span().address().0,initial);
        c.release(a).unwrap();
        let next = destination(&s);
        prop_assert_ne!(initial,next);
        c.drain().unwrap();
        let b = frame(&s,&mut c,first+1);
        prop_assert_eq!(c.channel(b).unwrap().span().address().0,next);
        let mut row = [0;20];
        c.read(&s,b,0,&mut row).unwrap();
        prop_assert_eq!(row,[first+1;20]);
        c.release(b).unwrap();
        c.stop(&s).unwrap();
    }
}

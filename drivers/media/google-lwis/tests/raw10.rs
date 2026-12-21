//! Primary image writers decode actual link and memory control words.
mod common;

use common::{BANKS, FINISH, FIRST, IMAGE, LAST, Model, Storage, channel, world};
use csi2::{Lanes, PacketId, Phy, Raw, frame};
use google_lwis::{
    Entry, Error, Fault, Invalid, Register, Response, Snapshot, Wait,
    zuma::capture::{
        Completion, Layout, Packing, Port, Raw10, State, Surface, regs,
        status::{Process, WriteError},
    },
};
use google_lwis_model::capture::{Core, Edge, Fault as Inject, abort};
use hw::time::{ms, us};
use proptest::prelude::*;
use sim::Sim;

const LINK: u8 = 3;
const COMMIT: [Entry<'static>; Raw10::ENTRIES] = [Entry::Ignore; Raw10::ENTRIES];
fn format() -> Raw10 {
    Raw10::new(LINK, 16, 4, Packing::Packed).unwrap()
}
fn prime<'a>(s: &Sim<Core>, storage: &'a mut Storage) -> Model<'a, 1> {
    let mut c = storage.images(s, s.mmio(), [FIRST], [IMAGE]).unwrap();
    c.start(s).unwrap();
    s.run(c.prepare_raw10(s, ms(1))).unwrap();
    c
}

fn offer(s: &Sim<Core>, link: u8, base: u8) {
    let rows = core::array::from_fn::<_, 4, _>(|y| [base + y as u8; 20]);
    s.with_device(|d, _| d.image(link, rows.each_ref().map(<[u8; 20]>::as_slice)));
}

#[test]
fn link_fields_and_register_bindings() {
    for i in 0..Port::COUNT {
        let port = Port::new(i).unwrap();
        let tree = Layout::new(4, 0x500, &[port]).unwrap();
        if i < 7 {
            let ptr = tree.image_pointer(port).unwrap();
            let bank = (usize::from(i) + 1) * 0x400;
            assert_eq!(ptr.low, Register::dword(4, 0x500 + bank + 0x1c0));
            assert_eq!(ptr.high, Some(Register::dword(4, 0x500 + bank + 0x1c4)));
            assert_eq!(ptr.shift, 0);
        } else {
            assert_eq!(tree.image_pointer(port), Err(Invalid::Paths.into()));
        }
        if port != FIRST {
            assert_eq!(tree.image_pointer(FIRST), Err(Invalid::Paths.into()));
        }
    }
    let layout = frame::Layout {
        id: PacketId::new(0, Raw::Bits10.dt()).unwrap(),
        rows: 4,
        lanes: Lanes::new(Phy::Cphy, &[1, 2, 0]).unwrap(),
        word_count: 20,
        markers: true,
    };
    assert_eq!(
        Raw10::from_packets(LINK, layout, Packing::Packed),
        Ok(format())
    );
    for malformed in [
        frame::Layout {
            id: PacketId::new(0, Raw::Bits12.dt()).unwrap(),
            ..layout
        },
        frame::Layout {
            id: PacketId::new(1, Raw::Bits10.dt()).unwrap(),
            ..layout
        },
        frame::Layout {
            word_count: 21,
            ..layout
        },
    ] {
        assert_eq!(
            Raw10::from_packets(LINK, malformed, Packing::Packed),
            Err(Invalid::Paths.into())
        );
    }
    assert_eq!(format().surface(64).unwrap(), IMAGE);
    assert_eq!(format().surface(usize::MAX), Err(Invalid::Span.into()));
}

#[test]
fn two_independent_links_one_retirement_after_both_dma_events() {
    let s = world();
    let mut st = Storage::new();
    let second = Port::image(6).unwrap();
    let stages = [format(), Raw10::new(1, 16, 4, Packing::Lsb16).unwrap()];
    let expanded = Surface {
        offset: 32,
        pitch: 64,
        rows: 4,
    };
    let mut c = st
        .images(&s, s.mmio(), [FIRST, second], [IMAGE, expanded])
        .unwrap();
    c.start(&s).unwrap();
    let edge = s.now();
    s.run(c.prepare_raw10(&s, ms(1))).unwrap();
    assert_eq!(s.now(), edge + ms(1));
    let mut program = [Entry::Ignore; 2 * Raw10::ENTRIES];
    let mut scratch = [Snapshot::EMPTY; BANKS];
    c.submit_raw10(&s, stages, &mut program).unwrap();
    let irq = c.irq_handle().unwrap();
    assert_eq!(c.on_irq(&s, irq.take_irq(&mut scratch)), Ok(None));
    offer(&s, 1, 3);
    s.advance(us(30));
    assert_eq!(c.on_irq(&s, irq.take_irq(&mut scratch)), Ok(None));
    assert!(c.pending());
    assert_eq!(c.waiting(), FIRST.bit());
    let state = c.channel(second).unwrap().status();
    assert!(state.image_complete());
    assert!(!state.complete());
    assert_eq!(
        state.events.process,
        Process::SOF | Process::EOF | Process::SHADOW | Process::DMA_DONE
    );
    assert!(c.completed().is_none());
    s.with_device(|m, _| {
        let bank = 7 * 0x400;
        assert_eq!(m.word(bank + 0x74), 4 << 16 | 16);
        assert_eq!(m.word(bank + 0x8c), 1 << 24 | 2 << 8);
        assert_eq!(m.word(bank + 0x2c), 0x1b);
        assert_eq!(m.word(bank + 0x150), 2);
        assert_eq!(m.word(bank + 0x154), 64);
        let address = c.channel(second).unwrap().span().address().0;
        assert_eq!(m.word(bank + 0x1c0), address as u32);
        assert_eq!(m.word(bank + 0x1c4), 1);
        assert!(!m.images_stopped());
    });
    offer(&s, LINK, 17);
    s.advance(us(30));
    let Some(Completion::Frame(frame)) = c.on_irq(&s, irq.take_irq(&mut scratch)).unwrap() else {
        panic!()
    };
    assert!(!c.pending());
    assert!(s.with_device(|d, _| d.images_stopped()));
    for y in 0..4 {
        let mut a = [0; 32];
        c.read(&s, frame, FIRST, 32 * y, &mut a).unwrap();
        assert_eq!(a[..20], [17 + y as u8; 20]);
        assert_eq!(a[20..], [0; 12]);
        let mut b = [0; 64];
        c.read(&s, frame, second, 64 * y, &mut b).unwrap();
        for (x, sample) in b[..32].as_chunks::<2>().0.iter().enumerate() {
            let code = 3 + y as u16;
            assert_eq!(
                u16::from_le_bytes(*sample),
                (code << 2) | ((code >> (2 * (x % 4))) & 3)
            );
        }
        assert_eq!(b[32..], [0; 32]);
    }
    c.stop(&s).unwrap();
}

#[test]
fn setup_is_cancellable_and_another_program_invalidates_it() {
    let s = world();
    let mut st = Storage::new();
    let mut c = st.images(&s, s.mmio(), [FIRST], [IMAGE]).unwrap();
    c.start(&s).unwrap();
    let mut work = COMMIT;
    let submit =
        |c: &mut Model<'_, 1>, work: &mut [Entry<'_>]| c.submit_raw10(&s, [format()], work);
    assert_eq!(submit(&mut c, &mut work), Err(Invalid::State.into()));
    assert_eq!(
        s.run(c.prepare_raw10(&s, ms(0))),
        Err(Invalid::Interval.into())
    );
    assert!(s.run_within(us(40), c.prepare_raw10(&s, ms(1))).is_none());
    assert!(submit(&mut c, &mut work).is_err());
    assert_eq!(c.cancel_setup(&s).unwrap().completed, 4);
    assert_eq!(submit(&mut c, &mut work), Err(Invalid::State.into()));
    s.run(c.prepare_raw10(&s, ms(1))).unwrap();
    s.run(c.configure(&s, &[], &mut Response::empty())).unwrap();
    assert_eq!(submit(&mut c, &mut work), Err(Invalid::State.into()));
    s.run(c.prepare_raw10(&s, ms(1))).unwrap();
    let mark = s.records().len();
    assert_eq!(submit(&mut c, &mut work[1..]), Err(Invalid::Storage.into()));
    assert_eq!(s.records().len(), mark);
    assert!(!c.pending());
    c.stop(&s).unwrap();
}

#[test]
fn rejects_foreign_pointers_and_unsafe_geometry_before_publication() {
    let s = world();
    let mut st = Storage::new();
    {
        let mut c = st.attach(&s, s.mmio(), [LAST]).unwrap();
        c.start(&s).unwrap();
        assert_eq!(
            s.run(c.prepare_raw10(&s, ms(1))),
            Err(Invalid::Paths.into())
        );
        c.stop(&s).unwrap();
    }
    for bad in [
        Surface { offset: 4, ..IMAGE },
        Surface { pitch: 48, ..IMAGE },
        Surface { rows: 3, ..IMAGE },
    ] {
        let mut c = st.images(&s, s.mmio(), [FIRST], [bad]).unwrap();
        c.start(&s).unwrap();
        let mut entries = COMMIT;
        let result = s
            .run(c.prepare_raw10(&s, ms(1)))
            .and_then(|()| c.submit_raw10(&s, [format()], &mut entries));
        assert_eq!(result, Err(Invalid::Span.into()));
        assert!(!c.pending());
        c.stop(&s).unwrap();
    }
    let mut c = prime(&s, &mut st);
    let mut work = COMMIT;
    let large = Raw10::new(0, 32, 4, Packing::Packed).unwrap();
    assert_eq!(
        c.submit_raw10(&s, [large], &mut work),
        Err(Invalid::Span.into())
    );
    let mut other = channel(&s, FIRST);
    c.exchange(&mut other).unwrap();
    assert_eq!(
        c.submit_raw10(&s, [format()], &mut work),
        Err(Invalid::Paths.into())
    );
    assert!(!c.pending());
    c.stop(&s).unwrap();
}

#[test]
fn failed_static_readback_does_not_arm_a_destination() {
    for reg in [
        regs::LOCH_ISP_RESOL,
        regs::LOCH_CTL,
        regs::LOCH_WDMA_MEM_FORMAT,
        regs::LOCH_WDMA_STRIDE,
        regs::LOCH_WDMA_BASE_LSB,
        regs::LOCH_WDMA_BASE_MSB,
        regs::LOCH_WDMA_CTX_EN,
    ] {
        let s = world();
        let mut st = Storage::new();
        let mut c = prime(&s, &mut st);
        s.with_device(|d, _| d.inject(Inject::Stuck(reg.offset)));
        let mut work = COMMIT;
        let err = c.submit_raw10(&s, [format()], &mut work);
        assert!(
            matches!(err, Err(Error::Device(Fault::Assertion { .. }))),
            "{reg:?}: {err:?}"
        );
        assert_eq!(c.state(), State::Failed);
        assert!(c.pending());
        s.with_device(|d, _| {
            assert_eq!(d.word(regs::LOCH_WDMA_CFG_EN.offset), 0);
            d.reset();
        });
        c.after_reset(&s).unwrap();
        assert!(!c.pending());
    }
}

#[test]
fn stale_or_duplicate_terminal_is_not_a_new_frame() {
    let s = world();
    let mut st = Storage::new();
    let mut c = prime(&s, &mut st);
    let mut work = COMMIT;
    let mut scratch = [Snapshot::EMPTY; BANKS];
    s.with_device(|d, _| d.inject(Inject::Edge(FIRST, Edge::Process(0x10))));
    c.submit_raw10(&s, [format()], &mut work).unwrap();
    assert_eq!(c.poll(&s, &mut scratch), Ok(None));
    assert!(matches!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Err(Error::Timeout {
            waiting_for: Wait::Capture,
            ..
        })
    ));
    offer(&s, LINK, 4);
    s.advance(us(25));
    s.with_device(|d, _| d.inject(Inject::Edge(FIRST, Edge::Process(0x10))));
    assert!(matches!(
        c.poll(&s, &mut scratch),
        Err(Error::Device(Fault::Capture { .. }))
    ));
    assert!(c.pending());
    c.abort(&s, &[abort(FIRST.bit())]).unwrap();
    assert_eq!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Ok(Completion::Aborted)
    );
    assert!(s.with_device(|d, _| d.images_stopped()));
    c.stop(&s).unwrap();
}

#[test]
fn a_release_readback_failure_pins_the_mapping_until_reset() {
    for reg in [
        regs::LOCH_WDMA_CTX_EN,
        regs::LOCH_WDMA_CFG_EN,
        regs::LOCH_WDMA_EN,
    ] {
        let s = world();
        let mut st = Storage::new();
        let mut c = prime(&s, &mut st);
        let mut work = COMMIT;
        offer(&s, LINK, 7);
        c.submit_raw10(&s, [format()], &mut work).unwrap();
        s.with_device(|d, _| d.inject(Inject::Stuck(reg.offset)));
        let mut scratch = [Snapshot::EMPTY; BANKS];
        assert_eq!(
            s.run(c.finish(&s, &mut scratch, FINISH)),
            Err(Fault::CaptureGate {
                offset: reg.offset,
                value: 1
            }
            .into())
        );
        assert!(c.pending());
        assert!(!s.with_device(|d, _| d.images_stopped()));
        assert!(c.completed().is_none());
        assert!(c.stop(&s).is_err());
        s.with_device(|d, _| d.reset());
        c.after_reset(&s).unwrap();
        assert!(!c.pending());
        assert_eq!(c.state(), State::Stopped);
    }
}

#[test]
fn cropped_payload_is_not_a_full_transport_frame() {
    let s = world();
    let mut st = Storage::new();
    let mut c = prime(&s, &mut st);
    let mut work = COMMIT;
    c.submit_raw10(&s, [format()], &mut work).unwrap();
    s.with_device(|d, _| d.image(LINK, [&[5; 20][..]; 3]));
    let mut scratch = [Snapshot::EMPTY; BANKS];
    assert_eq!(
        s.run(c.finish(&s, &mut scratch, FINISH)),
        Err(Fault::Capture {
            channels: 1,
            full: false
        }
        .into())
    );
    assert_eq!(
        c.channel(FIRST).unwrap().status().events.write,
        WriteError::SIZE
    );
    assert!(c.pending());
    c.abort(&s, &[abort(1)]).unwrap();
    s.run(c.finish(&s, &mut scratch, FINISH)).unwrap();
    c.stop(&s).unwrap();
}

proptest! {
    #[test]
    fn image_bounds_and_pitch(width in any::<u16>(), height in any::<u16>(), words in any::<bool>(), link in 0u8..=15){
        let bytes = if words { u32::from(width)*2 } else { u32::from(width)*5/4 };
        let pack = if words {Packing::Lsb16} else {Packing::Packed};
        let result = Raw10::new(link,width,height,pack);
        let fits = link < 12 && height>0 && width>0 && width<=52_428 && width%4 == 0;
        prop_assert_eq!(result.is_ok(),fits);
        if let Ok(mode) = result {
            prop_assert_eq!(mode.row_bytes(),bytes);
            let size = mode.surface(0).unwrap();
            prop_assert_eq!(size.pitch,bytes.div_ceil(32)*32);
            prop_assert_eq!(size.bytes().unwrap(),size.pitch as usize*usize::from(height));
        }
    }

    #[test]
    fn multiple_frames_keep_the_exact_ten_bits(code in 0u16..1024, step in 0u16..1024, index in 0u8..7, link in 0u8..12) {
        let s = world();
        let mut st = Storage::new();
        let port = Port::image(index).unwrap();
        let mut c = st.images(&s,s.mmio(),[port],[IMAGE]).unwrap();
        c.start(&s).unwrap();
        s.run(c.prepare_raw10(&s,ms(1))).unwrap();
        for packing in [Packing::Packed,Packing::Lsb16] {
            let image = Raw10::new(link,16,4,packing).unwrap();
            let mut scratch = [Snapshot::EMPTY; BANKS];
            let mut work = COMMIT;
            let samples = core::array::from_fn::<_,16,_>(|x| (code+step*x as u16)&1023);
            let mut row = [0;20];
            Raw::Bits10.pack_wire(&samples,&mut row).unwrap();
            c.submit_raw10(&s,[image],&mut work).unwrap();
            s.with_device(|d,_| d.image(link,[row.as_slice();4]));
            let Completion::Frame(frame) = s.run(c.finish(&s,&mut scratch,FINISH)).unwrap() else {panic!()};
            let mut actual = [0;32];
            c.read(&s,frame,port,32,&mut actual).unwrap();
            if packing==Packing::Packed {
                prop_assert_eq!(&actual[..20],&row);
            } else {
                prop_assert_eq!(actual.as_chunks::<2>().0.iter().map(|&v|u16::from_le_bytes(v)).collect::<Vec<_>>(),samples);
            }
            prop_assert!(s.with_device(|d,_| d.images_stopped()));
        }
        c.stop(&s).unwrap();
    }
}

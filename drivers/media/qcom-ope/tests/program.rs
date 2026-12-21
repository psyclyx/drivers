//! CDM ordering, arbitration groups and preflight.
use cdm::{Command, Composite, Decoder, Dmi, Span};
mod common;
use common::copy;
use qcom_ope::{Frame, Invalid, Layout, Pack, Plane, Pp, Tuning, Unpack, Work, Write, regs as r};

fn layout() -> Layout {
    Layout::new(0x2000, 256, 0x4000, 512).unwrap()
}
fn pairs(words: &[u32]) -> Vec<&[[u32; 2]]> {
    Decoder::new(words)
        .filter_map(|c| match c.unwrap() {
            Command::Random(p) => Some(p),
            _ => None,
        })
        .collect()
}
fn get(words: &[[u32; 2]], offset: usize) -> Option<u32> {
    words
        .iter()
        .find_map(|&[off, val]| (off as usize == offset).then_some(val))
}
#[test]
fn group_tail_preserves_global_stripe_indices_and_resamples() {
    let stripes = [copy(); 48];
    let frame = Frame::new(&stripes);
    assert_eq!(frame.groups(19).unwrap(), 3);
    let mut dst = [0; 1024];
    let n = frame.group(19, 2).encode(layout(), None, &mut dst).unwrap();
    let lists = pairs(&dst[..n]);
    assert_eq!(lists.len(), 10);
    for (i, list) in lists.iter().enumerate() {
        assert_eq!(list.last(), Some(&[r::RD_GO.offset as u32, 1]));
        assert_eq!(
            get(list, r::RM_META.offset),
            Some(8 + if i == 9 { 2 } else { 3 })
        );
        assert_eq!(get(list, r::WM_PERIOD.offset), (i == 0).then_some(10));
        assert_eq!(get(list, r::WM_PATTERN.offset), (i == 0).then_some(1 << 9));
        assert_eq!(get(list, r::RM_ADDRESS.offset), Some(0x2000));
        assert_eq!(get(list, r::WM_ADDRESS.offset), Some(0x4000));
    }
    assert_eq!(
        frame.group(19, 3).words(layout(), None),
        Err(Invalid::Stripes.into())
    );
    assert_eq!(
        frame.group(1, usize::MAX).words(layout(), None),
        Err(Invalid::Stripes.into())
    );
    assert_eq!(frame.groups(0), Err(Invalid::Stripes.into()));
    assert_eq!(
        Work::Batch(&[frame]).words(layout(), None),
        Err(Invalid::Stripes.into())
    );
    assert_eq!(Work::sampling(32).unwrap(), (32, 1 << 31));
    assert_eq!(Work::sampling(33), Err(Invalid::Stripes.into()));
}
#[test]
fn multiple_frames_wait_for_idle_and_disable_prefetch() {
    let stripes = [copy(); 2];
    let frames = [Frame::new(&stripes), Frame::new(&stripes[..1])];
    let work = Work::Batch(&frames);
    let mut dst = [0; 512];
    let n = work.encode(layout(), Some(0x1_0000), &mut dst).unwrap();
    let commands = Decoder::new(&dst[..n])
        .collect::<cdm::Result<Vec<_>>>()
        .unwrap();
    let events = commands
        .iter()
        .filter_map(|cmd| match cmd {
            Command::Composite { op, masks, .. } => Some((*op, masks[0])),
            _ => None,
        })
        .collect::<Vec<_>>();
    assert_eq!(commands[0], Command::Base(0x1_0000));
    assert_eq!(
        events,
        [
            (Composite::Clear, 5),
            (Composite::Wait, 1),
            (Composite::Wait, 1),
            (Composite::PrefetchDisable, 4),
            (Composite::Wait, 1),
            (Composite::Wait, 4)
        ]
    );
    let lists = pairs(&dst[..n]);
    assert_eq!(get(lists[0], r::RM_META.offset), Some(9));
    assert_eq!(get(lists[1], r::RM_META.offset), Some(10));
    assert_eq!(get(lists[2], r::RM_META.offset), Some(8));
}
#[test]
fn errors_leave_encoded_words_untouched() {
    let mut stripes = [copy(); 2];
    let mut dst = [0x5555_5555; 12];
    let size = Frame::new(&stripes).group(2, 0);
    let n = size.words(layout(), None).unwrap();
    assert_eq!(
        size.encode(layout(), None, &mut dst),
        Err(Invalid::Capacity(n).into())
    );
    assert_eq!(size.words(layout(), Some(1)), Err(Invalid::Command.into()));
    assert_eq!(
        size.words(layout(), Some(0xff_ff00)),
        Err(Invalid::Command.into())
    );
    stripes[1].input.plane.offset = 250;
    assert_eq!(
        Frame::new(&stripes)
            .group(2, 0)
            .encode(layout(), None, &mut dst),
        Err(Invalid::Buffer.into())
    );
    assert_eq!(dst, [0x5555_5555; 12]);
    assert_eq!(
        Work::Batch(&[]).words(layout(), None),
        Err(Invalid::Batch.into())
    );
    assert_eq!(
        Work::Batch(&[Frame::new(&stripes); 17]).words(layout(), None),
        Err(Invalid::Batch.into())
    );
}
#[test]
fn tuning_cannot_escape_into_status_or_dma_masters() {
    assert!(Pp::new(32, 8).is_err());
    assert!(Pp::new(0, 4).is_err());
    assert!(Pp::new(1, 13).is_err());
    assert!(Pp::new(31, 0x200).is_err());
    let last = Pp::new(31, 0x1fc).unwrap();
    assert_eq!(last.offset() as usize + 4, r::RD_VERSION.offset);
    assert_eq!(Pp::new(15, 0x3fc).unwrap().offset(), 0x29fc);
    let mut stripe = copy();
    let t = [Tuning::Registers {
        first: last,
        values: &[2, 3],
    }];
    stripe.tuning = &t;
    assert_eq!(
        Frame::new(&[stripe]).group(1, 0).words(layout(), None),
        Err(Invalid::Tuning.into())
    );
    let t = [Tuning::Table {
        port: last,
        mode: Dmi::Double,
        select: 2,
        source: Span::new(0x8000, 4).unwrap(),
    }];
    stripe.tuning = &t;
    assert_eq!(
        Frame::new(&[stripe]).group(1, 0).words(layout(), None),
        Err(Invalid::Command.into())
    );
}

#[test]
fn reject_invalid_groups_out_of_range_and_overlapping_masters() {
    assert_eq!(
        Layout::new(0x1000, 64, 0x1000, 64),
        Err(Invalid::Overlap.into())
    );
    assert_eq!(
        Layout::new(0xffff_ffc0, 65, 0x2000, 64),
        Err(Invalid::Buffer.into())
    );
    assert!(Layout::new(0xffff_ffc0, 64, 0x2000, 64).is_ok());
    let mut stripe = copy();
    stripe.input.unpack = Unpack::Mipi10;
    stripe.input.plane.width = 6;
    assert_eq!(stripe.validate(layout()), Err(Invalid::Geometry.into()));
    stripe = copy();
    stripe.chroma = Some(stripe.input);
    assert_eq!(stripe.validate(layout()), Err(Invalid::Planes.into()));
    stripe = copy();
    stripe.outputs[2] = stripe.outputs[0];
    assert_eq!(stripe.validate(layout()), Err(Invalid::Overlap.into()));
    stripe.outputs.fill(None);
    assert_eq!(stripe.validate(layout()), Err(Invalid::Planes.into()));
    let mut w = Write::new(Plane::new(0, 8, 2, 16), Pack::Mipi10);
    w.x_init = 1;
    assert_eq!(w.end(), Err(Invalid::Geometry.into()));
}

#[test]
fn every_stripe_sets_the_acquisition_mode_before_both_read_masters() {
    use hw::{BusAddr, Segment, dma::memory::Protected, testing::ZeroMmio};
    use qcom_ope::{Chroma, Config, Controller, Port, Stripe};
    let y = Plane::new(0, 8, 4, 8);
    let uv = Plane::new(64, 8, 2, 8);
    let dual = Stripe::semiplanar(Chroma::Nv12, y, uv)
        .semiplanar_output(Port::VideoY, Chroma::Nv21, y, uv)
        .unwrap();
    let stripes = [dual, copy(), dual];
    let frames = [Frame::new(&stripes), Frame::new(&stripes[..2])];
    let secure = Controller::secure(
        ZeroMmio,
        Protected::new((), Segment::new(BusAddr(0x2000), 256)),
        Protected::new((), Segment::new(BusAddr(0x4000), 512)),
        Config::default(),
    )
    .ok()
    .unwrap();
    for (l, mode) in [(secure.layout(), 1), (layout(), 0)] {
        let mut buf = [0u32; 1024];
        let n = Work::Batch(&frames).encode(l, None, &mut buf).unwrap();
        let lists = pairs(&buf[..n]);
        assert_eq!(lists.len(), 5);
        for list in lists {
            let security = r::RD_SECURITY.offset as u32;
            assert_eq!(list.iter().filter(|[r, _]| *r == security).count(), 1);
            let idx = list.iter().position(|[r, _]| *r == security).unwrap();
            assert_eq!(list[idx], [security, mode]);
            for r in [r::RM_CORE, r::RM_CORE.at(1, 0xa0), r::RD_GO] {
                assert!(
                    list.iter()
                        .position(|[reg, _]| *reg == r.offset as u32)
                        .unwrap()
                        > idx
                );
            }
        }
    }
}

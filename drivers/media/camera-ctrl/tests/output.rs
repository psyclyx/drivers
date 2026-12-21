//! Active areas, transmitted margins and VC- or data-type sidebands.
mod common;
use camera_ctrl::{Chip, Invalid, sensor::Mode};
use camera_ctrl_model::sensor::{Frame, TransmitError};
use common::mode;
use csi2::{
    DataType, Lanes, Link, PacketId, PackingError, Phy, Raw,
    frame::{self, Layout},
};
use proptest::prelude::*;

const CHIP: Chip = Chip::S5kgnk;
fn streams(mode: Mode) -> [Layout; 3] {
    let primary = mode
        .delivered(0, mode.width + 16, mode.height + 12, true)
        .unwrap();
    [
        primary,
        Layout {
            rows: primary.rows / 4,
            id: PacketId::new(1, Raw::Bits10.dt()).unwrap(),
            ..primary
        },
        Layout {
            rows: 2,
            word_count: mode.width + 16,
            id: PacketId::new(0, DataType::EMBEDDED8).unwrap(),
            markers: false,
            ..primary
        },
    ]
}

#[test]
fn preflight_uses_all_transmitted_bytes() {
    let mut m = mode(CHIP);
    let [a, b, c] = streams(m);
    let plan = m.outputs(CHIP, [a, b, c]).unwrap();
    let size = [a, b, c]
        .map(|p| p.encoded_bytes().unwrap())
        .iter()
        .sum::<usize>()
        - 2 * a.lanes.header_bytes();
    assert_eq!(plan.encoded_bytes(), size);
    assert_eq!(plan.channels(), 3);
    let ticks = u64::from(m.minimum_frame) * u64::from(m.line_clocks);
    let rate = (size as u64 * 8 * u64::from(m.clock_hz)).div_ceil(ticks);
    let lanes = m.link.lanes();
    m.link = lanes.required(rate).unwrap();
    assert_eq!(m.outputs(CHIP, [a, b, c]).unwrap(), plan);
    m.link = Link::new(lanes, m.link.rate() - 1).unwrap();
    assert!(m.outputs(CHIP, [a, b]).is_ok());
    assert_eq!(m.outputs(CHIP, [a, b, c]), Err(Invalid::Mode.into()));
    m.link = lanes
        .required(m.payload_rate(m.minimum_frame).unwrap())
        .unwrap();
    assert!(m.validate(CHIP).is_ok());
    assert_eq!(m.outputs(CHIP, [a]), Err(Invalid::Mode.into()));
}

#[test]
fn reject_mismatched_or_too_small_streams() {
    let m = mode(CHIP);
    let [a, b, c] = streams(m);
    let fail = Err(Invalid::Mode.into());
    for invalid in [
        Layout {
            lanes: Lanes::new(Phy::Cphy, &[1, 0, 2]).unwrap(),
            ..a
        },
        Layout {
            rows: m.height - 1,
            ..a
        },
        Layout {
            word_count: m.word_count().unwrap() - 5,
            ..a
        },
        Layout {
            word_count: a.word_count + 1,
            ..a
        },
        Layout {
            id: PacketId::new(0, Raw::Bits12.dt()).unwrap(),
            ..a
        },
    ] {
        assert_eq!(m.outputs(CHIP, [invalid, b, c]), fail);
    }
    assert_eq!(
        m.outputs(
            CHIP,
            [
                a,
                Layout {
                    word_count: b.word_count + 1,
                    ..b
                },
                c
            ]
        ),
        fail
    );
    assert_eq!(m.outputs(CHIP, [a, b, Layout { markers: true, ..c }]), fail);
    assert_eq!(m.outputs(CHIP, []), Err(Invalid::Mode.into()));
    assert_eq!(m.outputs(CHIP, [b, a]), Err(Invalid::Mode.into()));
    assert_eq!(m.outputs(CHIP, [a, a]), Err(Invalid::Mode.into()));
    assert_eq!(m.outputs(Chip::Imx471, [a]), Err(Invalid::Mode.into()));
    assert_eq!(
        m.delivered(1, m.width - 4, m.height, false),
        Err(Invalid::Mode.into())
    );
    let huge = Mode {
        height: u16::MAX,
        ..m
    };
    assert_eq!(
        huge.imx858_outputs(0, camera_ctrl::sensor::Imx858Output::Short { vc: 1 }, false),
        Err(Invalid::Mode.into())
    );
}

#[test]
fn misplaced_active_area_leaves_payload_untouched() {
    let m = Mode {
        width: 8,
        height: 4,
        ..mode(CHIP)
    };
    let source = Frame {
        width: m.width,
        height: m.height,
        ..Frame::default()
    };
    let [a, _, c] = streams(m);
    let mut payload = vec![0xa5; a.payload_bytes()];
    let size = payload.len();
    for (x, y, len) in [
        (17, 0, size),
        (0, 13, size),
        (0, 0, size - 1),
        (u16::MAX, u16::MAX, size),
    ] {
        assert_eq!(
            source.window(a, x, y, &mut payload[..len]),
            Err(TransmitError::Samples(PackingError::Length))
        );
    }
    assert_eq!(
        source.window(c, 0, 0, &mut payload),
        Err(TransmitError::Packet(frame::Error::DataType))
    );
    assert!(payload.iter().all(|&p| p == 0xa5));
}

proptest! {
    #[test]
    fn sample_origin_inside_arbitrary_packing_groups(
        columns in 1u16..8, lines in 1u16..8, depth in 0u8..3, left in 0u16..17, top in 0u16..13,
        orientation in 0u8..4
    ){
        let depth = [Raw::Bits10, Raw::Bits12, Raw::Bits14][usize::from(depth)];
        let m=Mode {width:columns*4,height:lines,depth,..mode(Chip::Imx858)};
        let width=m.width+16;
        let layout=m.delivered(1,width,lines+12,false).unwrap();
        let plan=m.outputs(Chip::Imx858,[layout]).unwrap();
        let source=Frame{width:m.width,height:m.height,orientation,counter:7,..Frame::default()};
        let mut payload=vec![255;layout.payload_bytes()];
        source.window(layout,left,top,&mut payload).unwrap();
        let mut dst=vec![0;plan.encoded_bytes()];
        plan.write(9,[&payload],&mut dst).unwrap();
        let (image,rest)=frame::Frame::inspect(layout.lanes,layout.id,&dst).unwrap();
        prop_assert!(rest.is_empty());
        prop_assert_eq!(image.report().stats.damaged,0);
        let mut row=vec![0;usize::from(width)];
        for (y,bytes) in (0u16..).zip(image.rows()) {
            depth.unpack_wire(bytes,&mut row).unwrap();
            for (x,&sample) in (0u16..).zip(&row) {
                let expected=if (left..left+m.width).contains(&x) && (top..top+lines).contains(&y) {
                    let x=if orientation&1==0{x-left}else{m.width-1-(x-left)};
                    let y=if orientation&2==0{y-top}else{lines-1-(y-top)};
                    7+x+3*y
                } else {0};
                prop_assert_eq!(sample,expected);
            }
        }
    }
}

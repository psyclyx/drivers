//! S3910 gestures in reports and the settings around them.
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
use spi_model::{SimSpi, TargetBus};
use syna_tcm::{
    Controller, Event, Protocol,
    dynamic::{Field, Report},
    gesture::{self, Custom, Direction, Gesture, Point, Processing, Refusal, Shape},
};
use syna_tcm_model::Panel;

/// Gesture identifier, both entities, then an empty object loop.
const FORMAT: &[u8] = &[
    0x10, 8, 0xc6, 48, 0xc7, 192, 0x18, 8, 1, 6, 4, 7, 4, 8, 16, 9, 16, 3, 0,
];
fn report(id: u8, info: [u8; 6], points: [u8; 24]) -> Vec<u8> {
    let mut r = vec![id];
    r.extend(info);
    r.extend(points);
    r.push(0);
    r
}

#[test]
fn fingerprint_press_over_both_protocols() {
    for protocol in [Protocol::V1, Protocol::V2] {
        let s = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut spi = SimSpi::new(TargetBus::default().with(0, Panel::new(protocol)));
        spi.bus.target::<Panel>(0).unwrap().format = FORMAT.to_vec();
        let mut touch = Controller::new(syna_tcm_model::CLIENT, 16);
        let mut buf = [0; 2048];
        s.go(touch.start(&mut spi, &s, &mut buf)).unwrap();
        s.go(async {
            touch
                .configure(&mut spi, &s, &mut buf, Processing::Firmware.setting())
                .await?;
            touch
                .reporting(&mut spi, &s, &mut buf, Report::Frame, false)
                .await?;
            let present = touch
                .parameter(&mut spi, &s, &mut buf, Field::TouchHold)
                .await?;
            let on = gesture::fingerprint(present | 0x10, 1);
            touch.configure(&mut spi, &s, &mut buf, on).await
        })
        .unwrap();
        let p = spi.bus.target::<Panel>(0).unwrap();
        let n = p.commands.len();
        assert_eq!(
            p.commands[n - 4..],
            [
                (0x24, vec![0x11, 2, 0]),
                (6, vec![0x23]),
                (0x23, vec![0xd4]),
                (0x24, vec![0xd4, 0x11, 0]),
            ]
        );
        let mut points = [0; 24];
        points[..6].copy_from_slice(&[0xe8, 0x03, 0xd0, 0x07, 0, 42]);
        p.queue(0x11, &report(0x80, [0; 6], points));
        let Event::Touch(t, None) = s.go(touch.report(&mut spi, &s, &mut buf)).unwrap() else {
            panic!()
        };
        assert_eq!(t.frame.active(), 0);
        assert_eq!(
            t.custom.unwrap().gesture(t.gesture),
            Ok(Gesture::Down(Point { x: 1000, y: 2000 }, 42))
        );
    }
}

#[test]
fn every_identifier_of_the_firmware() {
    let mut c = Custom {
        info: [1, 2, 3, 4, 0, 0],
        points: core::array::from_fn(|i| i as u8),
    };
    let tap = Point { x: 0x201, y: 0x403 };
    assert_eq!(c.gesture(1), Ok(Gesture::DoubleTap(tap)));
    assert_eq!(c.gesture(0x10), Ok(Gesture::Tap(tap)));
    let path = |c: &Custom, id| match c.gesture(id) {
        Ok(Gesture::Shape(s, p)) => {
            assert_eq!(p[0], Point { x: 0x100, y: 0x302 });
            assert_eq!(
                p[5],
                Point {
                    x: 0x1514,
                    y: 0x1716
                }
            );
            s
        }
        r => panic!("{r:?}"),
    };
    for (id, shape) in [
        (0x6d, Shape::Letter('M')),
        (0x73, Shape::Letter('S')),
        (0x77, Shape::Letter('W')),
        (4, Shape::Circle(None)),
    ] {
        assert_eq!(path(&c, id), shape);
    }
    for (code, shape) in [
        (0x41, Shape::Swipe(Direction::Right)),
        (0x48, Shape::Swipe(Direction::Up)),
        (0x81, Shape::DoubleSwipe(Direction::Left)),
        (0x84, Shape::DoubleSwipe(Direction::Down)),
    ] {
        c.info[4] = code;
        assert_eq!(path(&c, 2), shape);
    }
    c.info[2] = 0x20;
    assert_eq!(path(&c, 7), Shape::Heart(Some(false)));
    c.info[2] = 8;
    assert_eq!(path(&c, 5), Shape::Vee(Direction::Left));
    c.info = [8, 0, 1, 2, 3, 4];
    let at = Point { x: 0x201, y: 0x403 };
    assert_eq!(
        c.gesture(0x84),
        Ok(Gesture::Refused(Refusal::Elsewhere(at)))
    );
    c.info[2] = 3;
    assert!(c.gesture(3).is_err() && c.gesture(5).is_err() && c.gesture(0).is_err());
}

proptest! {
    #[test]
    fn any_entity_decodes_or_fails(id: u8, info: [u8; 6], points: [u8; 24]) {
        let c = Custom { info, points };
        if let Ok(Gesture::Shape(_, path)) = c.gesture(id) {
            let raw: Vec<u8> = path.iter().flat_map(|p| [p.x, p.y])
                .flat_map(u16::to_le_bytes).collect();
            prop_assert_eq!(&raw[..], &points[..]);
        }
    }
}

/// Every future ends within a minute of virtual time.
trait Bounded {
    fn go<F: Future>(&self, f: F) -> F::Output;
}
impl<D: sim::Device> Bounded for Sim<D> {
    fn go<F: Future>(&self, f: F) -> F::Output {
        self.run_within(core::time::Duration::from_secs(60), f)
            .expect("bounded")
    }
}

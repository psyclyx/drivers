//! Fields never spill into their neighbours.
use fb::{Format, Geometry};
use hw::{BusAddr, Segment};
use proptest::prelude::*;
use qcom_sde13::{Footprint, Frame, Pipe, Pipes, Plane, compression};
use scanout::{Image, Layer, Rect};

proptest! {
    #[test]
    fn accepted_layers_stay_on_the_panel(
        w in 1u32..1400, h in 1u32..3000, x in -20i32..1300, y in -20i32..2800, pipe in 0usize..6,
        stage in 0u8..14,
    ) {
        let bounds = Rect::from_size(1272, 2772);
        let mut layer = Layer::full(Image::rgb(
            Geometry::new(w, h, w * 4, Format::Argb8888).unwrap(),
            Segment::new(BusAddr(4096), w * h * 4),
        ));
        layer.dst = Rect::new(x, y, w, h);
        let planes = [Plane::new(Pipe::ALL[pipe], &layer, stage)];
        let frame = Frame { planes: &planes, ..Frame::BLACK };
        let fits = layer.dst.intersect(&bounds) == Some(layer.dst);
        prop_assert_eq!(frame.validate(bounds, Pipes::ALL).is_ok(), fits && stage <= 10);
    }

    #[test]
    fn tiles_cover_the_image(w in 1u32..5120, h in 1u32..4096) {
        let f = Footprint::calculate(w, h).unwrap();
        prop_assert!(f.pitch.iter().all(|&p| p <= 0xffff));
        prop_assert!(u64::from(f.total) >= u64::from(w) * u64::from(h) * 4);
    }

    #[test]
    fn latency_fits_its_field(half in 48u16..1280, height in 8u16..64) {
        let c = dsc::Config {
            geometry: dsc::Geometry {
                width: half * 2, height: height * 40, slice_width: half, slice_height: height,
            },
            version: dsc::Version::V1_2,
            profile: dsc::Profile::Deep,
            id: 0,
        };
        let n = compression::initial_lines(c).unwrap();
        // The budget is one slice width and 898 pixel clocks.
        prop_assert!(n * u32::from(half) >= 898 + u32::from(half));
        prop_assert!((n - 1) * u32::from(half) < 898 + u32::from(half));
    }
}

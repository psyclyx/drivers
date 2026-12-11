//! Property tests over the model: any valid mode programs the registers
//! the device then shows; any in-VRAM pan moves the scanout to the byte
//! the driver computed; anything drawn through `pure_fb` is what the
//! display shows.

#![allow(
    clippy::cast_possible_wrap,
    clippy::cast_sign_loss,
    clippy::single_match_else
)]

mod common;

use common::*;
use proptest::prelude::*;
use pure_bochs::pure_fb::{Rect, Rop};
use pure_bochs::{ModeStatus, mode};
use pure_bochs_model::ModelConfig;

const VRAM: usize = 2 << 20;

fn small() -> ModelConfig {
    ModelConfig {
        vram: VRAM,
        ..ModelConfig::default()
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn valid_modes_are_what_the_device_shows(w8 in 1u16..200, h in 1u16..1200) {
        let w = w8 * 8;
        let (sim, mut ctrl) = world(small());
        ctrl.probe(&sim).unwrap();
        let ok = mode::mode_valid(w.into(), h.into(), VRAM as u64) == ModeStatus::Ok;
        let r = ctrl.set_mode(w, h);
        prop_assert_eq!(r.is_ok(), ok);
        if let Ok(l) = r {
            let st = ctrl.read_state();
            prop_assert_eq!((st.xres, st.yres, st.bpp, st.virt_width), (w, h, 32, w));
            // The device's own virtual height agrees with the driver's.
            prop_assert_eq!(st.virt_height, l.yres_virtual);
            prop_assert_eq!(u64::from(l.yres_virtual) * u64::from(l.stride) <= VRAM as u64, true);
            let f = sim.with_device(|m, _| m.scanout().unwrap());
            prop_assert_eq!((f.width, f.height), (u32::from(w), u32::from(h)));
        }
    }

    #[test]
    fn pans_land_where_computed(w8 in 40u16..100, h in 100u16..300, x in 0u32..64, y in 0u32..400, vw8 in 0u32..40) {
        let w = w8 * 8;
        let (sim, mut ctrl) = world(small());
        ctrl.probe(&sim).unwrap();
        prop_assume!(ctrl.set_mode(w, h).is_ok());
        let stride = (u32::from(w) + vw8 * 8) * 4;
        match ctrl.set_base(x, y, stride, 0) {
            Ok(p) => {
                let (start, line) = sim.with_device(|m, _| m.scanout_base());
                prop_assert_eq!(line, stride);
                prop_assert_eq!(start, y * stride + x * 4);
                prop_assert_eq!(u32::from(p.y_offset) * stride + u32::from(p.x_offset) * 4, start);
            }
            Err(_) => {
                // Refused only when the visible area would leave VRAM.
                let end = u64::from(y * stride + x * 4) + u64::from(h - 1) * u64::from(stride) + u64::from(w) * 4;
                prop_assert!(end > VRAM as u64);
            }
        }
    }

    #[test]
    fn drawn_rectangles_are_displayed(rects in prop::collection::vec((0i32..640, 0i32..480, 1u32..200, 1u32..200, any::<u32>()), 1..6)) {
        let (sim, mut ctrl) = world(ModelConfig::bochs_display());
        bring_up(&sim, &mut ctrl, 640, 480);
        let mut model = vec![0u32; 640 * 480];
        with_scanout(&sim, &ctrl, |s| {
            for &(x, y, w, h, c) in &rects {
                let c = c & 0x00ff_ffff;
                s.fill(Rect::new(x, y, w, h), c, Rop::Copy);
                for yy in y..(y + h as i32).min(480) {
                    for xx in x..(x + w as i32).min(640) {
                        model[yy as usize * 640 + xx as usize] = c;
                    }
                }
            }
        });
        let f = sim.with_device(|m, _| m.scanout().unwrap());
        prop_assert_eq!(f.pixels, model);
    }
}

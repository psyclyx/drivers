//! Property tests: any `screen_info` (random bytes, and random valid modes
//! of every efidrm layout through the GOP) either is refused or binds a
//! framebuffer that fits its memory with a stride that holds a line; the
//! two binding paths agree whenever both accept.

mod common;

use common::*;
use proptest::prelude::*;
use pure_fb::Format;
use pure_simplefb::wire::screen_info::EFIDRM_FORMATS;
use pure_simplefb::{Config, Controller, ScreenInfo, sysfb};
use pure_simplefb_model::ModelConfig;

fn check_bound(c: &Controller) -> Result<(), TestCaseError> {
    let g = c.geometry();
    let cfg = c.config();
    prop_assert!(u64::from(g.height()) * u64::from(g.stride()) <= cfg.mem.len);
    prop_assert!(u64::from(g.stride()) >= g.format().min_pitch(g.width()));
    let m = c.map_range();
    prop_assert_eq!(m.start, cfg.mem.start);
    prop_assert!(
        m.len >= g.size() as u64 && m.len.is_multiple_of(4096) && m.len - (g.size() as u64) < 4096
    );
    Ok(())
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(256))]

    #[test]
    fn random_screen_info_never_misbinds(bytes in prop::collection::vec(any::<u8>(), 64), kind in prop::sample::select(vec![0x23u8, 0x70, 0x22, 0])) {
        let mut b = bytes;
        b[0x0f] = kind;
        let si = ScreenInfo::read(&b[..]);
        if let Ok(cfg) = Config::for_screen_info(&si)
            && let Ok(c) = Controller::new(cfg)
        {
            check_bound(&c)?;
        }
        if let Some(pd) = sysfb::parse_mode(&si)
            && let Ok(res) = sysfb::create_simplefb(&si, &pd)
        {
            prop_assert!(res.len % 4096 == 0);
            prop_assert!(res.len >= u64::from(pd.height) * u64::from(pd.stride));
        }
    }

    #[test]
    fn valid_gop_modes_bind(
        f in prop::sample::select(EFIDRM_FORMATS.to_vec()),
        w in 1u32..2000, h in 1u32..1200, pad_px in 0u32..64,
    ) {
        let stride = (w + pad_px) * f.cpp() as u32;
        prop_assume!(u16::try_from(stride).is_ok());
        let vram = (stride as usize * h as usize).next_multiple_of(1 << 16);
        let sim = world(ModelConfig { width: w, height: h, stride, format: f, vram, ..ModelConfig::default() });
        let si = gop_screen_info(&sim).unwrap();
        let c = Controller::new(Config::for_screen_info(&si).unwrap()).unwrap();
        prop_assert_eq!(c.geometry().format(), f);
        prop_assert_eq!((c.geometry().width(), c.geometry().height(), c.geometry().stride()), (w, h, stride));
        check_bound(&c)?;
        // The DT path names the same layout where the binding can.
        if let Ok(dt) = bind_dt(&sim) {
            prop_assert_eq!(dt.geometry(), c.geometry());
        }
        let _ = Format::Xrgb8888;
    }
}

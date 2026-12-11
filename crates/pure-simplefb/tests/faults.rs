//! Firmware that lies: every refused description, through both paths.

mod common;

use common::*;
use pure_fb::Format;
use pure_simplefb::{
    Config, Controller, Error, GopMode, Invalid, MemRange, PlatformData, Unsupported,
};
use pure_simplefb_model::{Fault, Firmware, ModelConfig};

#[test]
fn zero_width() {
    let sim = world_with(ModelConfig::default(), &[Fault::ZeroWidth]);
    assert_eq!(bind_si(&sim), Err(Error::Invalid(Invalid::Width(0))));
    assert_eq!(bind_dt(&sim), Err(Error::Invalid(Invalid::Width(0))));
}

#[test]
fn stride_shorter_than_a_line() {
    let sim = world_with(ModelConfig::default(), &[Fault::Stride(1000)]);
    assert!(matches!(
        bind_si(&sim),
        Err(Error::Invalid(Invalid::Stride { stride: 1000, .. }))
    ));
    // simpledrm takes the stride; the geometry check refuses it.
    assert!(matches!(
        bind_dt(&sim),
        Err(Error::Invalid(Invalid::Stride { .. }))
    ));
}

#[test]
fn stride_beyond_the_memory() {
    let sim = world_with(ModelConfig::default(), &[Fault::Stride(8192)]);
    assert_eq!(
        bind_si(&sim),
        Err(Error::Invalid(Invalid::Stride {
            stride: 8192,
            max: (4 << 20) / 768
        }))
    );
}

#[test]
fn less_memory_than_the_mode() {
    let sim = world_with(ModelConfig::default(), &[Fault::Memory(1 << 20)]);
    assert!(matches!(
        bind_si(&sim),
        Err(Error::Invalid(Invalid::Stride { .. }))
    ));
    assert_eq!(
        bind_dt(&sim),
        Err(Error::Invalid(Invalid::VramTooSmall {
            need: 4096 * 768,
            have: 1 << 20
        }))
    );
    let si = screen_info(&sim);
    let pd = pure_simplefb::sysfb::parse_mode(&si).unwrap();
    assert!(pure_simplefb::sysfb::create_simplefb(&si, &pd).is_err());
}

#[test]
fn no_base_address() {
    let sim = world_with(ModelConfig::default(), &[Fault::NoBase]);
    assert_eq!(bind_si(&sim), Err(Error::Invalid(Invalid::NoBase)));
    assert_eq!(bind_dt(&sim), Err(Error::Invalid(Invalid::NoBase)));
}

#[test]
fn text_mode_and_vanished_display() {
    let sim = world_with(ModelConfig::default(), &[Fault::TextMode]);
    assert_eq!(
        bind_si(&sim),
        Err(Error::Unsupported(Unsupported::VideoType(0x22)))
    );
    assert!(pure_simplefb::sysfb::parse_mode(&screen_info(&sim)).is_none());
    let sim = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(
        bind_si(&sim),
        Err(Error::Unsupported(Unsupported::VideoType(0)))
    );
}

#[test]
fn layouts_efidrm_does_not_bind() {
    // BGR565 is not in efidrm's table; an 8-bit depth (RGB332 included) is
    // a palette to Linux.
    let sim = world(ModelConfig {
        format: Format::Bgr565,
        stride: 2048,
        ..ModelConfig::default()
    });
    let si = screen_info(&sim);
    assert_eq!(
        Config::for_screen_info(&si),
        Err(Error::Unsupported(Unsupported::Layout))
    );
    let c8 = pure_simplefb::ScreenInfo { lfb_depth: 8, ..si };
    assert_eq!(
        Config::for_screen_info(&c8),
        Err(Error::Unsupported(Unsupported::Indexed))
    );
    let (mut info, base, size) = sim.with_device(|m, _| m.gop());
    info[12] = 3; // PixelBltOnly
    assert_eq!(GopMode::read(&info, base, size).screen_info(), None);
}

#[test]
fn unknown_format_name_and_vesa_dt_mismatch() {
    let pd = PlatformData {
        width: 640,
        height: 480,
        stride: 0,
        format: "r8g8b8a8",
    };
    assert_eq!(
        Config::for_platform_data(&pd, MemRange::new(0x1000, 1 << 20)),
        Err(Error::Unsupported(Unsupported::FormatName))
    );
    let sim = world(ModelConfig {
        firmware: Firmware::Vesa,
        ..ModelConfig::default()
    });
    // A mapping shorter than the map range is refused.
    let fb = bind_si(&sim).unwrap();
    let mut short = vec![0u8; 100];
    assert!(matches!(
        fb.surface(&mut short),
        Err(Error::Invalid(Invalid::VramTooSmall { have: 100, .. }))
    ));
    let _ = Controller::new;
}

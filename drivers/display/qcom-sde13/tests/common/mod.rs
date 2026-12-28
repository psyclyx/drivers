//! Link of the production panels.
use dsi::{Format, Link, Mode, Traffic};
/// The panel of the phone at 165 Hz.
pub(crate) const LINK: Link = Link {
    mode: Mode {
        clock_khz: 627_110,
        hdisplay: 1272,
        hsync_start: 1298,
        hsync_end: 1300,
        htotal: 1326,
        vdisplay: 2772,
        vsync_start: 2830,
        vsync_end: 2832,
        vtotal: 2874,
        interlace: false,
        phsync: false,
        pvsync: false,
        width_mm: 71,
        height_mm: 157,
    },
    channel: dsi::Channel::new(0).unwrap(),
    lanes: 4,
    format: Format::Rgb888,
    traffic: Traffic::Command,
    continuous: false,
    eot: true,
    compression: Some(dsc::Config {
        geometry: dsc::Geometry {
            width: 1272,
            height: 2772,
            slice_width: 636,
            slice_height: 22,
        },
        version: dsc::Version::V1_2,
        profile: dsc::Profile::Deep,
        id: 0,
    }),
};

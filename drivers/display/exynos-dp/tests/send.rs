//! Future placement checks for a Send-capable HAL and DMA provider.
mod common;
use common::{config, mode, playback};
use dma_model::Model;
use exynos_dp::Controller;
use hw::{
    NopHal,
    testing::{ZeroMmio, assert_send},
};
fn measured(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {}", size_of_val(&f));
    drop(f);
}
#[test]
fn controller_is_send() {
    let mut dp = Controller::new(ZeroMmio, config()).unwrap();
    let mut op = async |_| true;
    let mut dma = Model::default();
    measured("start", dp.start(&NopHal, &mut op));
    measured("probe", dp.probe(&NopHal));
    measured("train", dp.train(&NopHal, &mut op));
    measured("read_edid", dp.read_edid(&NopHal, 0, &mut [0; 128]));
    measured("video", dp.video(&NopHal, mode(), None));
    measured("service", dp.service(&NopHal));
    measured("automated_test", dp.automated_test(&NopHal, &mut op));
    measured("start_audio", dp.start_audio(&NopHal, &mut dma, playback()));
    measured("stop_audio", dp.stop_audio(&NopHal, &mut dma));
    measured("stop", dp.stop(&NopHal, &mut op));
}

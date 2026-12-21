//! Train a simulated sink, select its preferred mode, start video and
//! a PCM tone, then process one interrupt and power the connector down.
use dp::alt::Pin;
use exynos_dp::{Audio, Config, Controller, Depth, Events, Format, Sampling, Video};
use exynos_dp_model::{LinkModel, ModelConfig, resources};
use fb::Edid;
use sim::{DMA_BASE, Sim};
fn main() {
    let cfg = ModelConfig::default();
    let s = Sim::new(LinkModel::new(cfg), DMA_BASE);
    let mut dp = Controller::new(s.mmio(), Config::new(Pin::C, cfg.link)).unwrap();
    let mut provider = resources(&s);
    s.run(dp.start(&s, &mut provider)).unwrap();
    let sink = s.run(dp.probe(&s)).unwrap();
    let mut block = [0; 128];
    s.run(dp.read_edid(&s, 0, &mut block)).unwrap();
    let mode = Edid::new(&block[..]).unwrap().preferred_mode().unwrap();
    let trained = s.run(dp.train(&s, &mut provider)).unwrap();
    s.run(dp.video(&s, Video::rgb(mode, Depth::Eight), None))
        .unwrap();
    let tone = Audio::stereo(Sampling::Hz48000, Format::Word16);
    dp.start_tone(tone).unwrap();
    s.with_device(|m, _| {
        m.raise(Events {
            video: 128,
            ..Events::default()
        });
    });
    let event = dp.irq_handle().take_irq().unwrap();
    assert!(dp.on_irq(event).unwrap().vsync);
    println!(
        "{} sinks, {:?}, {}x{} at {} Hz, {} Hz PCM",
        sink.count,
        trained.link,
        mode.hdisplay,
        mode.vdisplay,
        mode.vrefresh(),
        tone.rate.hz()
    );
    s.run(dp.stop_tone(&s)).unwrap();
    dp.stop_video(&s).unwrap();
    s.run(dp.sink_power(&s, false)).unwrap();
    s.run(dp.stop(&s, &mut provider)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.held(), (false, None));
        assert!(m.violations().is_empty(), "{:?}", m.violations());
    });
}

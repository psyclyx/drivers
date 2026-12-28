//! Read a monitor, train the link and show a picture.
use qcom_dp::{Config, Depth, Lanes, Pin, Rate, State, Video};
use qcom_dp_model::{Board, Held, Monitor, bind, link, resources};
use sim::{DMA_BASE, Sim};
fn main() {
    let monitor = Monitor::new(link(Rate::Hbr3, Lanes::Four));
    let sim = Sim::new(Board::new(monitor), DMA_BASE);
    let mut dp = bind(sim.mmio(), Config::canoe(Pin::C, false)).unwrap();
    let mut op = resources(&sim);
    sim.run(async {
        dp.start(&sim, &mut op).await?;
        dp.probe(&sim).await?;
        let mut block = [0; 128];
        dp.read_edid(&sim, 0, &mut block).await?;
        let mode = fb::Edid::new(&block[..]).unwrap().preferred_mode().unwrap();
        let training = dp.train(&sim, &mut op).await?;
        println!(
            "{} x {} on {:?}",
            mode.hdisplay, mode.vdisplay, training.link
        );
        let depth = Depth::Eight;
        dp.start_video(&sim, &mut op, Video { mode, depth }).await?;
        assert_eq!(dp.state(), State::Running);
        dp.stop(&sim, &mut op).await
    })
    .unwrap();
    sim.with_device(|b, _| {
        assert_eq!(b.held, Held::NONE);
        assert_eq!(b.errors, [] as [&str; 0]);
    });
}

//! Sample a waveform and its endpoint pauses.
use qcom_lpg::Controller;
use qcom_lpg_model::{CONFIG, WAVE, bus, sample};
fn main() {
    let mut b = bus();
    let mut c = Controller::new(CONFIG).unwrap();
    let h = hw::NopHal::new();
    hw::hal::block_on(
        async {
            c.start(&mut b, &h).await.unwrap();
            c.apply(&mut b, &h, 0, WAVE).await.unwrap();
            for step in 0..10 {
                println!(
                    "{} ms, count {}",
                    step * 60,
                    sample(&mut b, CONFIG, 0, step * 60).unwrap().1
                );
            }
            c.stop(&mut b, &h).await.unwrap();
        },
        || {},
    );
}

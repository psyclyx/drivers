//! Commit a window and check its composed pixels.
use exynos_decon::{Config, Engine, Frame, Output, Source, Timing, Trigger, Window};
use exynos_decon_model::{Display, bind};
use sim::{DMA_BASE, Sim};
fn main() {
    let t = Timing {
        width: 800,
        height: 600,
        refresh: 60,
        output: Output::Dsi0,
        trigger: Trigger::Te0,
        compression: None,
        encoders: 0,
        ten_bit: false,
    };
    let s = Sim::new(Display::default(), DMA_BASE);
    let mut c = bind(s.mmio(), Config::new(Engine::Primary, t, 1)).unwrap();
    c.configure(&s).unwrap();
    let win = Window::new(0, Source::Color(0xff12_3456), t.bounds());
    s.run(c.commit(&s, &Frame::new(&[win]))).unwrap();
    s.run(c.wait_frame(&s)).unwrap();
    s.with_device(|d, _| assert_eq!(d.sample(799, 599, |_, _, _| 0), 0x0012_3456));
    s.run(c.stop(&s)).unwrap();
    let mut dqe = exynos_decon_model::histogram::secure(&s, s.mmio());
    dqe.configure(t.width, t.height).unwrap();
    s.with_device(|m, _| {
        m.set(
            exynos_decon_model::QUALITY,
            exynos_decon::regs::DQE_HIST_BIN,
            0x1256_3412,
        );
    });
    let mut bins = [0; 256];
    let path = dqe
        .secure_bins(&s, 0, &mut s.alloc(512, 64), &mut bins)
        .unwrap();
    assert_eq!(&bins[..2], &[0x3412, 0x1256]);
    println!("DECON composition and {path:?} histogram ok");
}

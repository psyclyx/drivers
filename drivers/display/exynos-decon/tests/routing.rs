//! Protection mask and firmware transaction shared between the preprocessor
//! and quality engine.
use exynos_decon::{
    quality::{Dqe, Secure},
    regs::DQE_TOP_IMG_SIZE,
};
use exynos_decon_model::{
    Display, QUALITY, Stall,
    histogram::{BASE, SERVICE},
};
use exynos_dpp::{Channel, Config, Protection};
use exynos_dpp_model::{Engine, bind, monitor};
use exynos_pmu::{
    Error as PmuError, Fault as PmuFault,
    protected::{Mode, Route, Window},
};
use exynos_pmu_model::protected::Routing;
use sim::{DMA_BASE, Sim};
use smccc_model::Conduit;
#[test]
fn shared_writes() {
    let d = Sim::new(Display::default(), DMA_BASE);
    let smc = || Conduit::new(&d, hw::Window::new(d.mmio(), SERVICE));
    let route = Routing::new(smc);
    let regs = Window::new(hw::Window::new(d.mmio(), QUALITY), &route, BASE, 0x6000).unwrap();
    let mut dqe = Dqe::new(regs, Secure::new(smc(), BASE, 1).unwrap());
    let engine = Sim::new(Engine::default(), DMA_BASE);
    let mut c = bind(engine.mmio(), Config::new(Channel::Graphics(4))).unwrap();
    let mut m = monitor(&engine, engine.mmio());
    engine.run(c.configure(&engine)).unwrap();
    let mut protection = Protection::new(0).unwrap();
    dqe.configure(640, 480).unwrap();
    d.with_device(|dev, _| assert_eq!(dev.calls.len(), 0));
    protection
        .set(&mut c, &mut m, true, |on| route.select(on))
        .unwrap();
    assert_eq!(route.mode(), Mode::Protected);
    dqe.configure(1280, 720).unwrap();
    assert_eq!(route.error(), None);
    let size = 720 * 65_536 + 1280;
    d.with_device(|dev, _| {
        assert_eq!(dev.calls.len(), 8);
        assert_eq!(
            dev.calls[0],
            [0x8200_0504, BASE.0 + 4, 1, u64::from(size), 0, 0, 0, 0]
        );
        assert_eq!(dev.reg(QUALITY, DQE_TOP_IMG_SIZE), size);
        dev.inject(Some(Stall::Protected));
    });
    // On an infallible MMIO write path the transaction owner checks the
    // shared latch before allowing the next display trigger.
    assert_eq!(dqe.configure(800, 600), Err(exynos_decon::Error::Gone));
    assert_eq!(
        route.error(),
        Some(PmuError::Device(PmuFault::Firmware(-3)))
    );
    protection
        .set(&mut c, &mut m, false, |on| route.select(on))
        .unwrap();
    assert_eq!(route.mode(), Mode::Failed);
    assert_eq!(dqe.configure(800, 600), Err(exynos_decon::Error::Gone));
    d.with_device(|dev, _| {
        assert_eq!(dev.calls.len(), 9);
        assert_eq!(dev.reg(QUALITY, DQE_TOP_IMG_SIZE), size);
    });
}

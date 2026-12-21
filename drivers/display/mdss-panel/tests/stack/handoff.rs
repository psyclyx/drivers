//! Running DSC video and a matching live PMIC setup.
use super::{BASE, HOST, common, compare_scan, lane_config};
use fb::{Format, Geometry};
use hw::{Barrier, DmaBuffer, Fence, Segment, Window};
use mdss_panel::{Cabc, Controller, power::Retention};
use mdss_panel_model::{Chip, bus, config};
use qcom_dsi::{Controller as Dsi, Phy, pll::Clocks};
use qcom_dsi_model::{Host, PLL_OFFSET, PhyModel};
use qcom_sde::{Frame, Pipe, Plane};
use qcom_sde_model::{Display, bind};
use qcom_spmi_model::windows;
use qpnp::{Pin, pins::Mode};
use regulator::sequence::Sequence;
use scanout::{Image, Layer};
use sim::{Access, DMA_BASE, Sim};

#[test]
fn uninterrupted_picture_and_light_through_refresh_change() {
    let pmic = Sim::new(common::model(), DMA_BASE);
    let registers = pmic.mmio();
    let mut spmi = qcom_spmi::Controller::new(windows(&registers), common::ARB);
    spmi.start(&pmic).unwrap();
    let mut reset = pmic
        .run(Pin::probe(&mut spmi, &pmic, qpnp_model::BANK, 2))
        .unwrap();
    pmic.run(reset.configure(&mut spmi, &pmic, Mode::Output(false), common::PAD))
        .unwrap();

    let lane = Sim::new(PhyModel::default(), DMA_BASE);
    let pll = Window::new(lane.mmio(), PLL_OFFSET);
    let rates = Clocks::video(&BASE, None).unwrap();
    let host = Sim::new(Host::new(bus(Chip::Nt36672c)), DMA_BASE);
    let display = Sim::new(Display::default(), DMA_BASE);
    let cfg = config();
    let video = qcom_sde::Config::new(BASE, 1);
    let light = || qcom_wled::Controller::new(qcom_wled_model::CONFIG).unwrap();
    let bias = || qcom_lcdb::Controller::new(qcom_lcdb_model::CONFIG).unwrap();
    let mut buffer = display.alloc(1024, 64);
    buffer.write_u32_le(0, 0xff12_3456);
    buffer.sync_for_device(0, buffer.len());
    display.fence(Fence::DmaWrite);
    display.with_device(|m, _| m.map(&buffer, false)).unwrap();
    let layer = Layer::full(Image::rgb(
        Geometry::new(16, 16, 64, Format::Argb8888).unwrap(),
        Segment::new(buffer.bus_addr(), 1024),
    ));
    let splash = Frame {
        planes: &[Plane::new(Pipe::Dma, &layer, 0)],
        ..Frame::BLACK
    };

    // The previous owner finishes the last frame and stops issuing commands.
    let (revision, old_command) = {
        let mut rails = [bias()];
        pmic.run(rails[0].start(&mut spmi, &pmic)).unwrap();
        let mut backlight = light();
        pmic.run(backlight.start(&mut spmi, &pmic)).unwrap();
        let mut p = common::power();
        pmic.run(p.pre_prepare(&mut rails, &mut reset, &mut spmi, &pmic))
            .unwrap();
        let mut phy = Phy::new(lane.mmio(), lane_config()).unwrap();
        let mut dsi = Dsi::with_dma(host.mmio(), HOST, host.alloc(256, 8), host.clone()).unwrap();
        host.run(dsi.stop(&host)).unwrap();
        host.run(dsi.reset_phy(&host)).unwrap();
        lane.run(phy.enable(&lane)).unwrap();
        lane.run(phy.lock(&lane, &pll, rates)).unwrap();
        dsi.start(&host).unwrap();
        let mut panel = Controller::new(&cfg).unwrap();
        pmic.run(p.prepare(&mut panel, &mut reset, &mut spmi, &pmic))
            .unwrap();
        host.run(panel.enable_link(&mut dsi, &host, &BASE)).unwrap();
        let mut source = bind(display.mmio(), video).unwrap();
        display.run(source.reset(&display)).unwrap();
        source.configure(&display).unwrap();
        source.submit(&display, &splash).unwrap();
        dsi.stream(&host, true).unwrap();
        display.run(source.finish(&display)).unwrap();
        host.run(panel.post_enable(&mut dsi, &host)).unwrap();
        pmic.run(panel.prepare_light(&pmic)).unwrap();
        pmic.run(backlight.brightness(&mut spmi, &pmic, 800))
            .unwrap();
        (dsi.revision().unwrap(), dsi.into_parts().1)
    };

    let mut rails = [bias()];
    pmic.run(rails[0].start(&mut spmi, &pmic)).unwrap();
    assert_eq!(rails[0].state(), qcom_lcdb::State::Active);
    let mut p = common::bias(Sequence::adopt);
    let mut backlight = light();
    pmic.run(backlight.handoff(&mut spmi, &pmic)).unwrap();
    assert_eq!(backlight.level(), 800);
    let begin = [
        lane.trace().len(),
        host.trace().len(),
        display.trace().len(),
    ];
    let packets = host.with_device(|m, _| m.link.bus.log.len());
    let mut phy = Phy::new(lane.mmio(), lane_config()).unwrap();
    phy.adopt(&lane, &pll, rates).unwrap();
    let mut dsi = Dsi::with_dma(host.mmio(), HOST, host.alloc(256, 8), host.clone()).unwrap();
    dsi.adopt(&host, revision).unwrap();
    let mut source = bind(display.mmio(), video).unwrap();
    assert!(source.handoff(&display).unwrap());
    source
        .adopt(&display, &splash, core::slice::from_ref(&buffer))
        .unwrap();
    let mut panel = Controller::new(&cfg).unwrap();
    panel.handoff(&host);
    for (trace, start) in [lane.trace(), host.trace(), display.trace()]
        .into_iter()
        .zip(begin)
    {
        assert!(
            trace[start..]
                .iter()
                .all(|a| !matches!(a, Access::Write { .. }))
        );
    }
    host.with_device(|m, _| assert_eq!(m.link.bus.log.len(), packets));
    assert!(pmic.run(reset.get(&mut spmi, &pmic)).unwrap());
    compare_scan(&host, &display, source.timing());
    drop(old_command);

    source.arm_interrupts(&display).unwrap();
    dsi.interrupts(true).unwrap();
    host.run(panel.check(&mut dsi, &host)).unwrap();
    host.run(panel.cabc(&mut dsi, &host, Cabc::Ui)).unwrap();
    let next = BASE.with_vfp_refresh(60).unwrap();
    dsi.mode_set(&host, next).unwrap();
    source.mode_set(&display, next).unwrap();
    display.run(source.commit(&display, &splash)).unwrap();
    host.with_device(|d, _| d.vblank());
    assert!(dsi.take_irq().unwrap().unwrap().video);
    compare_scan(&host, &display, source.timing());
    display.with_device(|d, cx| {
        assert_eq!(d.violations(), []);
        assert_eq!(d.sample(cx, 0, 0), Some(0x12_3456));
    });
    assert_eq!(backlight.level(), 800);
    pmic.run(backlight.brightness(&mut spmi, &pmic, 0)).unwrap();
    host.run(panel.pre_disable(&mut dsi, &host)).unwrap();
    display.run(source.stop(&display)).unwrap();
    drop(buffer);
    dsi.stream(&host, false).unwrap();
    host.run(panel.disable(&mut dsi, &host)).unwrap();
    pmic.run(p.unprepare_panel(&mut panel, Retention::Off, &mut reset, &mut spmi, &pmic))
        .unwrap();
    host.run(dsi.drain(&host)).unwrap();
    host.run(dsi.stop(&host)).unwrap();
    lane.run(phy.unlock(&lane, &pll)).unwrap();
    phy.disable(&lane).unwrap();
    pmic.run(p.off(&mut rails, &mut spmi, &pmic)).unwrap();
    pmic.run(backlight.stop(&mut spmi, &pmic)).unwrap();
    pmic.run(rails[0].stop(&mut spmi, &pmic)).unwrap();
}

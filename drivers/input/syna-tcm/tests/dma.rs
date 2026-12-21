//! Continued touch and capacitive image report via USI and PL330.
use exynos_usi_model::{SPI_CONFIG, link::fixture};
use syna_tcm::{Controller, Event, Protocol};
use syna_tcm_model::{CLIENT, Panel, touch};

#[test]
fn combined_dma() {
    let targets = spi_model::TargetBus::default().with(CLIENT.cs, Panel::new(Protocol::V2));
    let s = fixture::world(SPI_CONFIG, targets);
    let (mut bus, tokens) = fixture::start(&s, SPI_CONFIG, 128);
    let mut c = Controller::new(CLIENT, 19);
    let mut buf = [0; 2048];
    s.run(c.start(&mut bus, &s, &mut buf)).unwrap();
    let mut report = vec![11, 0];
    report.extend(touch(2, 789, 1234));
    let mut data: Vec<_> = (0u16..52).flat_map(u16::to_le_bytes).collect();
    data.extend([0x23, 1, 0x3f, 0x82]);
    report.extend((data.len() as u16).to_le_bytes());
    report.extend(data);
    s.with_device(|m, _| {
        m.packets.clear();
        m.port
            .spi
            .target::<Panel>(CLIENT.cs)
            .unwrap()
            .queue(0xc5, &report);
    });
    let Event::Touch(t, Some(heat)) = s.run(c.report(&mut bus, &s, &mut buf)).unwrap() else {
        panic!()
    };
    assert_eq!(t.frame.active(), 4);
    let mut channels = [0; 52];
    let mut matrix = [0; 576];
    heat.decode(&mut channels, &mut matrix).unwrap();
    assert_eq!(matrix, [0x123; 576]);
    s.with_device(|m, _| {
        assert_eq!(m.packets.len(), 1);
        assert!(m.packets.iter().all(|p| p.tx && p.rx && p.width == 1));
    });
    fixture::finish(&s, bus, tokens);
}

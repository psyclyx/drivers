//! 32-bit Kepler exchange over PL330, controller FIFO and one chip select.
mod common;
use common::{SPI, fast};
use exynos_gnss::{BLOCK, Controller};
use exynos_gnss_model::Model;
use exynos_usi::{Config, Protocol};
use exynos_usi_model::link::fixture;
use hw::time::{ms, us};

#[test]
fn padded_exchange_and_receive() {
    let mut radio = Model::default();
    let cfg = Config::zumapro(
        Protocol::Spi {
            cs: SPI.cs,
            feedback: 1,
            setup: us(5),
        },
        8_000_000,
    );
    let targets = spi_model::TargetBus::default().with(SPI.cs, radio.clone());
    let s = fixture::world(cfg, targets);
    let (mut bus, tokens) = fixture::start(&s, cfg, 128);
    let mut client = Controller::new(fast(&radio)).unwrap();
    assert!(!client.start(&mut radio, &s).unwrap());
    let tx: [u8; 263] = core::array::from_fn(|i| i as u8);
    let reply: [u8; 264] = core::array::from_fn(|i| !(i as u8));
    radio.reply(&reply);
    let mut rx = [0; 264];
    let n = s
        .run_within(
            ms(30),
            client.exchange(&mut bus, &mut radio, &s, &tx, &mut rx),
        )
        .unwrap()
        .unwrap();
    assert_eq!(n, 264);
    assert_eq!(rx, reply);
    s.with_device(|m, _| {
        assert_eq!(m.packets.len(), 2);
        assert!(m.packets.iter().all(|p| p.width == 4 && p.tx && p.rx));
        assert_eq!(m.port.spi.messages.len(), 1);
        assert_eq!(m.port.spi.messages[0].1[..263], tx);
        assert_eq!(m.port.spi.messages[0].1[263], 0);
    });
    let mut block = [0; BLOCK];
    radio.deliver(&tx[..BLOCK]);
    let irq = client.irq_handle().take_irq(&radio).unwrap().unwrap();
    client.on_irq(irq);
    assert_eq!(
        s.run(client.receive(&mut bus, &mut radio, &s, &mut block))
            .unwrap(),
        BLOCK
    );
    assert_eq!(block, tx[..BLOCK]);
    assert_eq!(radio.errors(), 0);
    assert_eq!(s.with_device(|m, _| m.packets.len()), 2);
    client.stop(&mut radio, &s).unwrap();
    fixture::finish(&s, bus, tokens);
}

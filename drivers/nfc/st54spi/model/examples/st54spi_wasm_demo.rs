//! SPI through the USI FIFO with synthetic T=1 reset, size negotiation and APDU.
use iso7816::t1::MAX_BLOCK;
use sim::{DMA_BASE, Sim};
use spi_model::TargetBus;
use st54spi::{
    Config, Power,
    t1::{Card, Config as Protocol},
};
use st54spi_model::{CLIENT, Control, t1::Peer};
fn device() -> exynos_usi_model::UsiModel {
    let mut target = Peer::default();
    target.reply(&[0x2a, 0x90, 0]);
    let mut m = exynos_usi_model::UsiModel::new(exynos_usi_model::ModelConfig {
        protocol: adapter().protocol,
    });
    m.spi = TargetBus::default().with(CLIENT.cs, target);
    m
}
fn adapter() -> exynos_usi::Config {
    exynos_usi::Config {
        input_hz: CLIENT.max_hz * 4,
        ..exynos_usi_model::SPI_CONFIG
    }
}
fn run(s: &Sim<exynos_usi_model::UsiModel>, mmio: impl hw::Mmio) -> Result<(), hw::Kind> {
    s.run_within(hw::time::ms(200), async {
        let mut pins = Control::default();
        let mut bus = exynos_usi::Controller::new(mmio, adapter()).map_err(|e| e.kind())?;
        bus.start(s).await.map_err(|e| e.kind())?;
        let mut card = Card::new(Config::new(CLIENT, Power::St54LEnable), Protocol::GTO).unwrap();
        let mut scratch = [0; MAX_BLOCK];
        let mut link = card.link(&mut bus, &mut pins, &mut scratch);
        link.start(s).await.map_err(|e| e.kind())?;
        let mut out = [0; 8];
        let r = link
            .exchange(s, &[0x80, 0, 0, 1], &mut out)
            .await
            .map_err(|e| e.kind())?;
        assert!(r.status.success());
        assert_eq!(r.data, [0x2a]);
        assert!(!link.stop(s).unwrap());
        assert!(!pins.routed);
        Ok(())
    })
    .expect("bounded transfer")
}

fn main() {
    let h = Sim::new(device(), DMA_BASE);
    run(&h, h.mmio()).unwrap();
    h.with_device(|device, _| {
        let peer = device.spi.target::<Peer>(CLIENT.cs).unwrap();
        assert_eq!(peer.invalid, 0);
        assert_eq!(peer.controls, [0xc5, 0xc1, 0]);
        assert_eq!(peer.commands, [[0x80, 0, 0, 1]]);
        println!(
            "ST54 T=1 reset, negotiated and completed one APDU in {} selections",
            device.spi.messages.len()
        );
    });
}

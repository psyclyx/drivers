//! Lend and return a simulated USB stream to a QMI peer.
use qcom_uaudio::{Bus, Controller, Outcome, Slot, wire};
use qcom_uaudio_model::{CONFIG, Channel, Host, Model, ModelConfig, PLAY, Space};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut domain = Space::default();
    let mut invalidator = Channel::default();
    let mut host = Host::default();
    let mut peer = Model::new(ModelConfig::default());
    let mut slots = [Slot::EMPTY];
    let mut service = Controller::new(
        &mut slots,
        Bus {
            domain: &mut domain,
            invalidator: &mut invalidator,
        },
        CONFIG,
    )
    .unwrap();
    service.start(&s).unwrap();
    let mut scratch = [0; wire::REQUEST];
    peer.post(PLAY, 1);
    assert_eq!(
        s.run(service.service(&mut host, &mut peer, &s, &mut scratch)),
        Ok(Some(Outcome::Enabled(PLAY.token)))
    );
    let reply = peer.reply(0);
    let extent = reply.bytes(0x1a).unwrap();
    let size = u32::from_le_bytes(extent[76..80].try_into().unwrap());
    println!(
        "Lent {size} PCM bytes to the DSP on USB slot {}",
        reply.u32(0x12).unwrap()
    );
    peer.post(
        qcom_uaudio::Request {
            enable: false,
            ..PLAY
        },
        2,
    );
    s.run(service.disconnect(&mut host, &mut peer, &s, &mut scratch, PLAY.token.card))
        .unwrap();
    s.run(service.shutdown(&mut host, &s)).unwrap();
    assert!(domain.maps.is_empty());
    println!("All mappings retired");
}

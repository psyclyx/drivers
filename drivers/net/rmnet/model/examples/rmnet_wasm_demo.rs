//! Negotiate MAP v5 with a WDA peer, then loop a UDP packet through the data port.
use hw::ByteSource;
use qmi::wda;
use rmnet::{
    Checksum, Client, Completion, Config, Controller, Format, Inbound, Interface, Request, Route,
    Service, Tables,
};
use rmnet_model::{Model, ModelConfig};
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let sim = Sim::new(FlatRegs::new(4), DMA_BASE);
    let mut interfaces = [Interface::new()];
    let mut c = Controller::new(
        Tables {
            interfaces: &mut interfaces,
            bearers: &mut [],
            flows: &mut [],
        },
        Config::LINUX,
    )
    .unwrap();
    let mut service = Client::new(Service::Admin, [0; 128], [0; 128]).unwrap();
    let mut modem = Model::service(Service::Admin);
    let request = Request::Admin(wda::Request::Get(None));
    let Completion::Admin(wda::Reply::Format(answer)) = sim
        .run(service.execute(&mut modem, &sim, &mut c, request))
        .unwrap()
    else {
        panic!()
    };
    let format = Format::negotiated(answer, 4).unwrap();
    c.start(&sim, format).unwrap();
    c.bind(3, 1500, None).unwrap();
    let mut peer = Model::new(ModelConfig {
        format,
        loopback: true,
        ..ModelConfig::default()
    });
    let mut bytes = [0; 128];
    let mut tx = c.batch(&mut bytes).unwrap();
    let mut packet = [0; 32];
    packet[0] = 0x45;
    packet[8] = 64;
    packet[9] = 17;
    packet[12..20].copy_from_slice(&[192, 0, 2, 1, 198, 51, 100, 5]);
    packet[28..].copy_from_slice(b"test");
    raw_ip::repair(&mut packet, raw_ip::Checksum::Full).unwrap();
    let n = tx
        .push(
            sim.now(),
            Route {
                checksum: Checksum::Offload,
                ..Route::new(3)
            },
            &packet,
        )
        .unwrap();
    assert!(tx.try_send(&sim, &mut peer).unwrap());
    drop(tx);
    let wire = peer.queue.pop_front().unwrap();
    let mut rx = c.receive(wire.as_slice()).unwrap();
    let Some(Inbound::Packet(ip)) = rx.next(&mut c, sim.now()).unwrap() else {
        panic!()
    };
    assert_eq!(raw_ip::verify(&ip.bytes), Ok(raw_ip::Status::Valid));
    println!(
        "mux {} sent {n} MAP bytes and received {} IP bytes",
        ip.mux,
        ip.bytes.len()
    );
    c.stop(&sim).unwrap();
}

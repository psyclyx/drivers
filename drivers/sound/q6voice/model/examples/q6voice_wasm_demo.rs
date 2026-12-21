//! Exchange one voice packet each way through a simulated ADSP.
use q6::voice::{Codec, Control, Device, Event, Format, Frame, Packet, id};
use q6voice::{Config, Controller, Graph, Options, Role, Step, Window};
use q6voice_model::{Model, Port};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut table = s.alloc(128, 128);
    let mut memory = [Window::new(s.alloc(8192, 4096), Role::Exchange).unwrap()];
    let mut bytes = [0; 768];
    let ctrl = Control::voip(Codec::voip(id::AMR_WB));
    let mut session = Controller::new(
        1,
        ctrl,
        Config {
            cvp_api: 2,
            ..Config::LINUX
        },
        &mut bytes,
        Some(&mut table),
        &mut memory,
    )
    .unwrap();
    let format = Format {
        rate: 16_000,
        bits: 16,
        channels: &[3],
    };
    let graph = Graph {
        device: Device {
            tx: 0x1001,
            tx_topology: id::TX_SM_ECNS_V2,
            rx: 0x1000,
            rx_topology: id::RX_DEFAULT,
            reference: None,
        },
        tx: format,
        rx: format,
        reference: None,
    };
    s.run(async {
        let mut port = Port(&s);
        let mut client = session.bind(&mut port, |_: Event<'_>| {});
        let version = client.start(&s).await.unwrap();
        client.open(&s).await.unwrap();
        client.map(&s, 0).await.unwrap();
        client.shared(&s, 0).await.unwrap();
        client.graph(&s, graph).await.unwrap();
        client.run(&s, Options::LINUX).await.unwrap();
        let uplink = Packet {
            timestamp: 20,
            frame: Frame {
                media: id::AMR_WB,
                bytes: &[0x4d; 32],
            },
        };
        s.with_device(|peer, bus| {
            peer.encode(bus, 1, uplink);
            peer.request(1);
        });
        assert_eq!(client.step(&s).unwrap(), Step::Event);
        let mut output = [0; 64];
        let packet = client.controller().read_encoded(&s, &mut output).unwrap();
        assert_eq!(packet, uplink);
        assert!(client.consume(&s).unwrap());
        assert_eq!(client.step(&s).unwrap(), Step::Event);
        assert!(client.decode(&s, packet).unwrap());
        client.stop(&s).await.unwrap();
        s.with_device(|m, _| {
            let voice = m.session(1);
            assert!(voice.clean());
            assert_eq!(voice.decoded[0].2, packet.frame.bytes);
            println!(
                "CVD {version:?} returned {} bytes across {} APR requests",
                voice.decoded[0].2.len(),
                m.link.requests.len()
            );
        });
    });
}

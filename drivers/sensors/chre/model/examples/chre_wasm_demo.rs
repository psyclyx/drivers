//! Query a synthetic runtime, enumerate its app and send reliable data.
use chre::{Buffers, Code, Config, Controller, Message, Notice, Receipt, wire::Nanoapp};
use chre_model::{Application, Model};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut peer = Model::default();
    peer.apps.insert(
        0x42,
        Application {
            version: 3,
            ..Application::default()
        },
    );
    let mut request = [0; 1020];
    let mut packet = [0; 1020];
    let mut receipts = [Receipt::EMPTY; 4];
    let mut client = Controller::new(
        Config::LINUX,
        Buffers {
            request: &mut request,
            packet: &mut packet,
            receipts: &mut receipts,
        },
    )
    .unwrap();
    let mut dispatch = |_: Notice<'_>| Code::DESTINATION_NOT_FOUND;
    client.start(&s).unwrap();
    let Message::Hub(info) = s
        .run(client.execute(&mut peer, &s, Message::QueryHub, &mut dispatch))
        .unwrap()
    else {
        panic!()
    };
    assert!(info.reliable);
    let Message::Apps(list) = s
        .run(client.execute(&mut peer, &s, Message::ListApps, &mut dispatch))
        .unwrap()
    else {
        panic!()
    };
    let app = list.get(0).unwrap().id;
    let message = Message::Nanoapp(Nanoapp {
        reliable: true,
        sequence: 81,
        ..Nanoapp::new(app, 3, 14, b"hello")
    });
    peer.drop_status = 1;
    let before = peer.sent.len();
    let Message::Delivery(status) = s
        .run(client.execute(&mut peer, &s, message, &mut dispatch))
        .unwrap()
    else {
        panic!()
    };
    assert_eq!(status.code, Code::OK);
    assert_eq!(peer.sent.len(), before + 2);
    assert_eq!(peer.sent[before], peer.sent[before + 1]);
    println!(
        "App {app} acknowledged sequence {} after one retry",
        status.sequence
    );
    client.stop(&s).unwrap();
}

//! Query a QM35 and configure one application session.
use qm35::{
    Config, Controller, Rails,
    client::{Client, DataOptions, Incoming},
};
use qm35_model::{Model, ModelConfig, pins};
use sim::{DMA_BASE, FlatRegs, Sim};
use spi::Mode;
use uci::{Command, Message, Notice, Reply, Tlv, command::Scope, data::Data, session::Flow};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut target = Model::new(ModelConfig {
        fragment: 6,
        ..ModelConfig::default()
    });
    let spi = spi::Client {
        cs: 3,
        max_hz: 7_000_000,
        mode: Mode::Mode0,
    };
    let mut c = Controller::new(Config::new(spi, pins(), Rails::VDD1)).unwrap();
    s.run(c.start(&mut target, &s, &mut async |_, _| true))
        .unwrap();
    let mut tx = [0; 32];
    let mut rx = [0; 64];
    let mut rsp = [0; 128];
    let mut body = [0; 32];
    let mut host = Client::new(&mut tx, &mut rx, &mut rsp).unwrap();
    let init = Command::Init {
        id: 2,
        session_type: 1,
    }
    .message(&mut body)
    .unwrap();
    let response = s
        .run(host.call(&mut c, &mut target, &s, init, &mut |_| {}))
        .unwrap();
    let Reply::Session(handle) = response.success().unwrap() else {
        panic!()
    };
    let token = handle.unwrap_or(2);
    let mut flow = Flow::new(token);
    for command in [
        Command::Set(Scope::Session(token), &[Tlv { id: 4, value: &[8] }]),
        Command::Start(token),
        Command::Stop(token),
        Command::Deinit(token),
    ] {
        let m = command.message(&mut body).unwrap();
        let mut notify = |event: Incoming<'_>| {
            if let Incoming::Packet(f) = event {
                let n = Notice::parse(Message {
                    id: f.id,
                    payload: f.payload,
                })
                .unwrap();
                flow.update(&n).unwrap();
            }
        };
        let reply = s
            .run(host.call(&mut c, &mut target, &s, m, &mut notify))
            .unwrap();
        println!("{command:?} {:?}", reply.success().unwrap());
        while s
            .run(host.pump(&mut c, &mut target, &s, &mut notify))
            .unwrap()
        {}
        if matches!(command, Command::Start(_)) {
            let mut storage = [0; 80];
            let m = Data {
                token,
                peer: 3,
                sequence: 8,
                bytes: &[1; 64],
            }
            .send(&mut storage)
            .unwrap();
            let mut sender = host.sender(&mut flow, m, DataOptions::AOSP).unwrap();
            let sent = s
                .run(sender.finish(&mut c, &mut target, &s, &mut |_| {}))
                .unwrap();
            assert!(sent.success());
            println!(
                "{} logical bytes, {} transmissions",
                sender.submitted(),
                sent.count
            );
        }
    }
    s.run(c.stop(&mut target, &s, &mut async |_, _| true))
        .unwrap();
    assert_eq!(target.errors, 0);
}

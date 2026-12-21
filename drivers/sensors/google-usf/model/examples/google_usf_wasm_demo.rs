//! Discover a sensor, subscribe, decode a sample and acknowledge stop.
use google_usf::{
    Answer, Binary32, Buffers, Command, Config, Controller, Mode, Notice, Sampling, Slot, kind,
    uuid, wire::MTU,
};
use google_usf_model::{Descriptor, Model, Row};
use sim::{DMA_BASE, FlatRegs, Sim};

fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut peer = Model::default();
    peer.add(Descriptor::new(22, kind::ACCELEROMETER, c"Acceleration"));
    let mut request = [0; 2048];
    let mut packet = [0; MTU];
    let mut assembly = [0; 2048];
    let mut reply = [0; 2048];
    let mut slots = [Slot::new(); 2];
    let buffers = Buffers {
        request: &mut request,
        packet: &mut packet,
        assembly: &mut assembly,
        reply: &mut reply,
        slots: &mut slots,
    };
    let mut ctrl = Controller::new(Config::LINUX, 1, buffers).unwrap();
    ctrl.start(&s).unwrap();
    let mut events = |_: Notice<'_>| {};
    let Answer::Server(manager) = s
        .run(ctrl.execute(&mut peer, &s, Command::Lookup(uuid::SENSORS), &mut events))
        .unwrap()
    else {
        panic!()
    };
    let Answer::List(list) = s
        .run(ctrl.execute(&mut peer, &s, Command::List(manager), &mut events))
        .unwrap()
    else {
        panic!()
    };
    let handle = list.get(0).unwrap();
    let Answer::Info(info) = s
        .run(ctrl.execute(&mut peer, &s, Command::Info(handle), &mut events))
        .unwrap()
    else {
        panic!()
    };
    let cmd = Command::Start(info.sensor, Sampling::new(Mode::Continuous, 7, 10_000_000));
    let Answer::Sampling(token) = s
        .run(ctrl.execute(&mut peer, &s, cmd, &mut events))
        .unwrap()
    else {
        panic!()
    };
    let components = [
        Binary32::default(),
        Binary32::default(),
        Binary32::from_scaled(981, 100).unwrap(),
    ];
    peer.samples(
        token.id(),
        &[Row {
            stamp: 15_000_000,
            accuracy: 4,
            values: &components,
        }],
    )
    .unwrap();
    ctrl.advance(&mut peer, &s, &mut |notice| {
        let Notice::Samples(Some(owner), matrix) = notice else {
            panic!()
        };
        assert_eq!(owner, token);
        let sample = matrix.samples().next().unwrap();
        let vector = sample
            .values()
            .map(|v| v.scaled(1000).unwrap())
            .collect::<Vec<_>>();
        assert_eq!(vector, [0, 0, 9810]);
        println!("{} ns, acceleration {:?} mm/s²", sample.timestamp, vector);
    })
    .unwrap();
    s.run(ctrl.execute(&mut peer, &s, Command::Stop(token), &mut events))
        .unwrap();
    ctrl.stop(&s).unwrap();
}

//! One logical channel receiving packets from two physical services.
use aoc_channel::{Channel, Config, Controller, Endpoint, Flow, Lane, MAX_PACKET, Service, Slot};
use aoc_channel_model::{Model, ModelConfig};
use ipc::Packet;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let ep = Endpoint {
        service: Service::Chre,
        lane: Lane::Wake,
    };
    let mut slots = [Slot::<128>::EMPTY; 8];
    let mut channels = [Channel::new(&mut slots, Flow::linux(4).unwrap()).unwrap()];
    let mut bytes = [0; MAX_PACKET];
    let mut ctrl = Controller::new(Config::LINUX, &mut bytes, &mut channels).unwrap();
    let mut fw = Model::new(ModelConfig {
        echo: true,
        busy: 0,
    });
    ctrl.start(&s).unwrap();
    let id = s.run(ctrl.open(&mut fw.link(ep), &s, ep, 0)).unwrap();
    let mut out = [0; 128];
    {
        let mut queue = fw.link(ep);
        let mut port = ctrl.port(&mut queue, &s, id).unwrap();
        assert!(port.try_send(b"hello").unwrap());
        assert_eq!(port.try_recv(&mut out), Ok(Some(5)));
        assert_eq!(&out[..5], b"hello");
    }
    assert!(fw.deliver(ep.sibling(), id, false, b"background"));
    ctrl.pump(&mut fw.link(ep.sibling()), &s, ep.sibling())
        .unwrap();
    let info = ctrl.receive(id, &mut out).unwrap().unwrap();
    assert!(!info.wakes());
    assert_eq!(&out[..info.bytes], b"background");
    s.run(ctrl.close(&mut fw.link(ep), &s, id)).unwrap();
    ctrl.stop(&s).unwrap();
    println!(
        "{} foreground requests, {} host wakes",
        fw.sent.len(),
        ctrl.take_wakes()
    );
}

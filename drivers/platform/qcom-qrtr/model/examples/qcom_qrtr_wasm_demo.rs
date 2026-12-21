//! QMI service discovery, echo and orderly shutdown on an in-memory edge.
use hw::NopHal;
use ipc::Packet;
use qcom_qrtr::{Config, Controller, Endpoint, Event, Service, Slot};
use qcom_qrtr_model::Model;
fn main() {
    let mut p = Model::new(1, 4);
    let service = Service::qmi(65, 1, 0).unwrap();
    let server = p.register(service, 7);
    p.echo = true;
    let mut payload = [0; 64];
    let mut slots = [Slot::new(&mut payload)];
    let mut eps = [Endpoint::new(0x4000, &mut slots)];
    let (mut rx, mut tx) = ([0; 128], [0; 128]);
    let mut c = Controller::<4, 4>::new(&mut eps, &mut rx, &mut tx, Config::new(1)).unwrap();
    let h = NopHal::new();
    c.begin(&h).unwrap();
    for _ in 0..10 {
        if c.pump(&h, &mut p).unwrap() == Event::Idle {
            break;
        }
    }
    assert_eq!(c.lookup(service), Some(server.address));
    c.bind(0, server.address).unwrap();
    let mut port = c.port(&h, &mut p, 0).unwrap();
    assert!(port.try_send(b"test").unwrap());
    let mut out = [0; 8];
    assert_eq!(port.try_recv(&mut out), Ok(Some(4)));
    assert_eq!(&out[..4], b"test");
    c.request_stop(&h).unwrap();
    for _ in 0..4 {
        if c.state() == qcom_qrtr::State::Stopped {
            break;
        }
        c.pump(&h, &mut p).unwrap();
    }
    assert_eq!(c.state(), qcom_qrtr::State::Stopped);
    println!("QRTR echo ok");
}

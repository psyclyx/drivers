//! QMI request and response over QRTR, GLINK, SMEM and IPCC.
use hw::{Bound, time::ms};
use qcom_glink::{Channel, Config as Link, Name, Slot as Intent};
use qcom_glink_model::{Message, ModelConfig, Shared};
use qcom_qrtr::{Config, Controller, Endpoint, Service, Slot};
use qmi::{Builder, Header as Request, Message as Reply, Status};
use qrtr::{Address, Command, Frame, Header, Kind, Server};
fn inbound(source: Address, dst: Address, kind: Kind, payload: &[u8]) -> Message {
    let mut b = [0; 128];
    let n = Header::new(kind, source, dst)
        .encode(&mut b, payload)
        .unwrap();
    Message::data(49, 1, true, &b[..n], 0)
}
#[test]
fn qmi_session() {
    let mut w = Shared::new(
        ModelConfig {
            echo: false,
            ..ModelConfig::default()
        },
        Link {
            fifo: 512,
            fragment: 96,
            ..Link::LINUX
        },
    );
    let mut storage = [0; 128];
    let mut slots = [Intent::new(&mut storage)];
    let mut channels = [Channel::<4>::new(Name::new(qrtr::CHANNEL).unwrap(), &mut slots).unwrap()];
    let mut link = w.begin(&mut channels);
    w.connect(&mut link, 0);
    let mut datagram = [0; 64];
    let mut queue = [Slot::new(&mut datagram)];
    let local = Address::new(1, 0x4000);
    let mut endpoints = [Endpoint::new(local.port, &mut queue)];
    let (mut rx, mut tx) = ([0; 128], [0; 128]);
    let mut ctrl =
        Controller::<4, 4>::new(&mut endpoints, &mut rx, &mut tx, Config::new(local.node)).unwrap();
    let service = Service::qmi(3, 1, 0).unwrap();
    let remote = Address::new(5, 0x32);
    let announce = Command::NewServer(Server {
        service,
        address: remote,
    });
    let control = |cmd: Command| {
        inbound(
            Address::control(remote.node),
            Address::control(local.node),
            cmd.kind(),
            &cmd.bytes(),
        )
    };
    let bound = Bound::new(ms(20), ms(1));
    let req = Request::request(0x3001, 0x43);
    let mut b = [0; 64];
    let mut builder = Builder::new(&mut b, req).unwrap();
    builder.u32(1, 0x1234).unwrap();
    let n = builder.finish().unwrap();
    w.post(&control(Command::Hello));
    {
        let mut transport = link.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
        w.s.run(ctrl.start(&w.s, &mut transport)).unwrap();
    }
    w.post(&control(announce));
    {
        let mut transport = link.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
        assert_eq!(
            w.s.run(ctrl.connect(&w.s, &mut transport, 0, service)),
            Ok(remote)
        );
        let mut client = ctrl.port(&w.s, &mut transport, 0).unwrap();
        assert_eq!(ipc::Packet::generation(&client), Some(1));
        w.s.run(ipc::send(&mut client, &w.s, &b[..n], bound))
            .unwrap();
    }
    w.s.with_device(|m, _| {
        let frame = Frame::parse(&m.peer.received.last().unwrap().1).unwrap();
        assert_eq!(frame.header, Header::new(Kind::Data, local, remote));
        let data = Reply::parse(frame.payload).unwrap();
        assert_eq!(data.header, req);
        assert_eq!(data.u32(1), Ok(0x1234));
    });
    let mut builder = Builder::new(&mut b, req.response()).unwrap();
    builder.status(Status::OK).unwrap();
    let n = builder.finish().unwrap();
    w.post(&inbound(remote, local, Kind::Data, &b[..n]));
    let mut transport = link.port(&w.s, w.memory.memory().unwrap(), 0).unwrap();
    let mut client = ctrl.port(&w.s, &mut transport, 0).unwrap();
    b.fill(0);
    let count =
        w.s.run(ipc::recv(&mut client, &w.s, &mut b, bound))
            .unwrap();
    let resp = Reply::parse(&b[..count]).unwrap();
    assert!(resp.header.matches(req));
    assert_eq!(resp.status(), Ok(Status::OK));
}

//! Share a guarded allocation and read one sector into it over QMI.
use hw::{Bound, BusAddr, time::us};
use ipc_model::Socket;
use qcom_rmtfs::{Access, Buffer, Config, Controller, Progress, Sharing, Slot};
use qcom_rmtfs_model::{Disk, Model, packet};
use qmi::rmtfs::{Direction, Entry, MAX_REQUEST, Request, Response, SECTOR, Vector};
use qrtr::Address;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let buffer = Buffer::new(
        s.alloc(3 * 4096, 4096),
        s.alloc(192, 64),
        true,
        Sharing::Modem,
    )
    .unwrap();
    let region = buffer.window().region();
    let mut m = Model::new(&s, region, Sharing::Modem);
    let peer = Address { node: 7, port: 8 };
    let cfg = Config::new(peer, Bound::new(us(500), us(10)));
    let mut slots = [Slot::new(b"demo", 4, Access::ReadOnly)];
    let mut cache = [0; MAX_REQUEST];
    let mut c = Controller::new(buffer, &mut slots, &mut cache, cfg).unwrap();
    let mut disk = Disk::new(&[4]);
    disk.volumes[0][2].fill(0xaa);
    let mut socket = Socket::new(1, MAX_REQUEST);
    let entries = [Entry {
        sector: 2,
        address: region.base as u32,
        count: 1,
    }];
    s.run(c.start(&mut m, &s)).unwrap();
    for (id, request, reply) in [
        (1, Request::Open(b"demo"), Response::Opened(0)),
        (
            2,
            Request::Allocate {
                caller: 0,
                bytes: 512,
            },
            Response::Buffer(region.base),
        ),
        (
            3,
            Request::Transfer {
                caller: 0,
                direction: Direction::Read,
                entries: Vector::new(&entries),
                force: false,
            },
            Response::Done,
        ),
        (4, Request::Close(0), Response::Done),
    ] {
        assert!(socket.post(peer, &packet(request, id)).unwrap());
        let result = s
            .run(c.service(
                &mut socket,
                &mut disk,
                &s,
                &mut [0; MAX_REQUEST],
                &mut [0; SECTOR],
            ))
            .unwrap();
        let Progress::Replied(delivery) = result else {
            unreachable!()
        };
        assert_eq!(delivery.response, reply);
        assert_eq!(socket.outgoing.pop_front().unwrap().0, peer);
        println!("{reply:?}");
    }
    let mut bytes = [0; SECTOR];
    s.with_bus(|b| b.read(BusAddr(region.base), &mut bytes));
    assert_eq!(bytes, [0xaa; SECTOR]);
    s.run(c.stop(&mut m, &s)).unwrap();
    assert!(!m.active);
}

//! Host-owned volumes, remote requests and guarded memory fixture.
#![allow(dead_code)]
use hw::{
    Bound, BusAddr, DmaBuffer,
    time::{ms, us},
};
use ipc_model::Socket;
use qcom_rmtfs::{
    Access, Buffer, Config, Controller, Delivery, Progress, Result, Sector, Sharing, Slot,
};
use qcom_rmtfs_model::{Disk, Model, packet};
use qmi::{
    Message,
    rmtfs::{Direction, Entry, MAX_REQUEST, Request, Response, SECTOR, Vector},
};
use qrtr::Address;
use sim::{DMA_BASE, FlatRegs, Sim, SimDma};
pub(crate) type Host = Sim<FlatRegs>;
pub(crate) type Dma = SimDma<FlatRegs>;
pub(crate) const PEER: Address = Address { node: 7, port: 9 };
pub(crate) const BOUND: Bound = Bound::new(us(300), us(10));
pub(crate) const OPEN: Request<'static> = Request::Open(b"scratch");
pub(crate) const CFG: Config = Config::new(PEER, BOUND);
pub(crate) const REFUSED: Response = Response::Refused(qmi::rmtfs::INTERNAL);
pub(crate) fn volumes() -> [Slot<'static>; 2] {
    [
        Slot::new(b"scratch", 16, Access::ReadWrite),
        Slot::new(b"cfg", 2, Access::ReadOnly),
    ]
}
pub(crate) fn world() -> Host {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
pub(crate) const fn allocate(bytes: u32) -> Request<'static> {
    Request::Allocate { caller: 0, bytes }
}
pub(crate) const fn io(
    caller: u32,
    direction: Direction,
    entries: &[Entry],
    force: bool,
) -> Request<'_> {
    Request::Transfer {
        caller,
        direction,
        entries: Vector::new(entries),
        force,
    }
}
pub(crate) struct Rig<'a> {
    pub(crate) s: &'a Host,
    pub(crate) c: Controller<'a, 'static, Dma, Dma>,
    pub(crate) monitor: Model<'a, FlatRegs>,
    pub(crate) disk: Disk,
    pub(crate) socket: Socket<Address>,
    pub(crate) data: Sector,
    pub(crate) rx: [u8; MAX_REQUEST],
    pub(crate) allocation: BusAddr,
    pub(crate) base: u32,
    tx: u16,
}
impl<'a> Rig<'a> {
    pub(crate) fn new(
        s: &'a Host,
        slots: &'a mut [Slot<'static>],
        cache: &'a mut [u8],
        cfg: Config,
    ) -> Self {
        let dma = s.alloc(3 * 4096, 4096);
        let allocation = dma.bus_addr();
        s.with_bus(|b| b.region_mut(allocation).fill(0xa5));
        let buffer = Buffer::new(dma, s.alloc(256, 64), true, Sharing::Navigation).unwrap();
        let region = buffer.window().region();
        Self {
            s,
            c: Controller::new(buffer, slots, cache, cfg).unwrap(),
            monitor: Model::new(s, region, Sharing::Navigation),
            disk: Disk::new(&[16, 2]),
            socket: Socket::new(4, MAX_REQUEST),
            data: [0; SECTOR],
            rx: [0; MAX_REQUEST],
            base: region.base as u32,
            allocation,
            tx: 0,
        }
    }
    pub(crate) fn start(&mut self) -> Result<()> {
        self.s.run(self.c.start(&mut self.monitor, self.s))
    }
    pub(crate) fn stop(&mut self) -> Result<()> {
        self.s.run(self.c.stop(&mut self.monitor, self.s))
    }
    pub(crate) fn service(&mut self) -> Result<Progress> {
        self.s
            .run_within(
                ms(2),
                self.c.service(
                    &mut self.socket,
                    &mut self.disk,
                    self.s,
                    &mut self.rx,
                    &mut self.data,
                ),
            )
            .expect("unbounded service")
    }
    pub(crate) fn submit(&mut self, request: Request<'_>) {
        self.tx = self.tx.wrapping_add(1);
        assert!(
            self.socket
                .post(self.c.config().peer, &packet(request, self.tx))
                .unwrap()
        );
    }
    pub(crate) fn receive(&mut self, delivery: Delivery) -> Response {
        let (to, b) = self.socket.outgoing.pop_front().unwrap();
        assert_eq!(to, self.c.config().peer);
        let m = Message::parse(&b).unwrap();
        assert!(m.header.matches(delivery.request));
        let reply = Response::parse(m).unwrap();
        assert_eq!(reply, delivery.response);
        reply
    }
    pub(crate) fn run(&mut self, request: Request<'_>) -> Response {
        self.submit(request);
        for _ in 0..=255 * 8 {
            match self.service().unwrap() {
                Progress::Replied(d) => {
                    assert!(!d.replayed);
                    assert_eq!(d.request.transaction, self.tx);
                    assert_eq!(d.request.id, request.id());
                    return self.receive(d);
                }
                Progress::More => (),
                Progress::Idle => panic!("missing request"),
            }
        }
        panic!("unbounded jobs")
    }
    pub(crate) const fn entry(&self, sector: u32, offset: u32, count: u32) -> Entry {
        Entry {
            sector,
            address: self.base + offset,
            count,
        }
    }
    pub(crate) fn payload(&self, offset: u32) -> Sector {
        let mut data = [0; SECTOR];
        self.s
            .with_bus(|b| b.read(BusAddr(u64::from(self.base + offset)), &mut data));
        data
    }
    pub(crate) fn seed(&self, offset: u32, byte: u8) {
        self.s
            .with_bus(|b| b.write(BusAddr(u64::from(self.base + offset)), &[byte; SECTOR]));
    }
    pub(crate) fn clean(&self) {
        self.s.with_bus(|b| {
            let data = b.region(self.allocation);
            assert_eq!(&data[..4096], &[0xa5; 4096]);
            assert_eq!(&data[4096..8192], &[0; 4096]);
            assert_eq!(&data[8192..], &[0xa5; 4096]);
        });
    }
}
macro_rules! fixture {
    ($name:ident,$cfg:expr) => {
        let s = $crate::common::world();
        let mut slots = $crate::common::volumes();
        let mut cache = [0u8; qmi::rmtfs::MAX_REQUEST];
        let mut $name = $crate::common::Rig::new(&s, &mut slots, &mut cache, $cfg);
    };
    ($name:ident) => {
        fixture!($name, $crate::common::CFG);
    };
}
pub(crate) use fixture;

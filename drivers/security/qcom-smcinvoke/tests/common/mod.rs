//! Synthetic service policy and client environment.
use hw::time::ms;
use qcom_smcinvoke::{
    Config, Controller, Event, FEATURE, Handle, Method, Received, Server, Service, Slot, Timeouts,
};
use qcom_smcinvoke_model::Model;
use qtee::{Counts, FEATURE_VERSION, Operation, Status};
use sim::{FlatRegs, Sim, SimDma};
pub(crate) const DONE: Event = Event::Complete(Status::OK);
pub(crate) const UID: u32 = 42;
const fn method(op: u16, counts: u16, received: &'static [Received]) -> Method<'static> {
    Method {
        operation: Operation(op),
        counts: Counts::packed(counts),
        received,
    }
}
const SERVICES: &[Service<'_>] = &[
    FEATURE,
    Service {
        uid: UID,
        methods: &[
            method(7, 0x11, &[]),
            method(8, 0x100, &[]),
            method(9, 0x200, &[]),
            method(10, 0x1000, &[Received::Remote(FEATURE_VERSION)]),
            method(11, 0x1100, &[Received::Local]),
            method(12, 0, &[]),
            method(13, 0x21, &[]),
        ],
    },
];
const SERVERS: &[Server<'_>] = &[Server {
    id: 16,
    methods: &[
        method(44, 0x11, &[]),
        method(45, 0x1100, &[Received::Local]),
        method(46, 0x100, &[Received::Remote(FEATURE_VERSION)]),
    ],
}];
pub(crate) const CFG: Config<'static> = Config {
    services: SERVICES,
    servers: SERVERS,
    timeouts: Timeouts {
        sleep: ms(8),
        ..Timeouts::LINUX
    },
    ..Config::kernel(8)
};
pub(crate) fn open<'a>(
    s: &'a Sim<FlatRegs>,
    slots: &'a mut [Slot],
) -> (
    Controller<'a, SimDma<FlatRegs>>,
    Model<'a, FlatRegs>,
    Handle,
) {
    let mut c = Controller::new(s.alloc(8192, 4096), slots, CFG).unwrap();
    let mut f = Model::new(s);
    assert_eq!(s.run(c.start(&mut f, s)), Ok(DONE));
    assert_eq!(s.run(c.open(&mut f, s, UID)), Ok(DONE));
    let client = c.object(0).unwrap().unwrap();
    (c, f, client)
}

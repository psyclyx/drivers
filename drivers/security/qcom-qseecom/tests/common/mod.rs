//! Shared synthetic application and listener.
use hw::{Bound, time::ms};
use qcom_qseecom::{
    Application, Config, Controller, Event, Handle, Method, Ownership, Profile, Server, Timeouts,
};
use qcom_qseecom_model::Model;
use qtee::app::{Format, Listener, Width};
use sim::{FlatRegs, Sim, SimDma};
pub(crate) const PROFILE: Profile<'static> = Profile {
    name: b"source",
    width: Width::Bits64,
    ownership: Ownership::Managed,
    methods: &[
        Method {
            opcode: 7,
            request: 6,
            response: 5,
            format: Format::Padded,
        },
        Method {
            opcode: 12,
            request: 68,
            response: 12,
            format: Format::Exact,
        },
    ],
};
pub(crate) const L: Listener = Listener {
    id: 11,
    context: 0x1111,
    blocked: false,
};
pub(crate) const CONFIG: Config = Config {
    timeouts: Timeouts {
        busy: Bound::new(ms(20), ms(10)),
    },
    ..Config::kernel(4)
};
pub(crate) fn ready<'a, 'p, 's>(
    s: &'s Sim<FlatRegs>,
    apps: &'a mut [Application<'p>],
    servers: &'a mut [Server],
) -> (
    Controller<'a, 'p, SimDma<FlatRegs>>,
    Model<'s, FlatRegs>,
    Handle,
) {
    let mut c = Controller::new(s.alloc(512, 64), apps, servers, CONFIG).unwrap();
    let mut f = Model::new(s);
    f.firmware.apps.insert(PROFILE.name.to_vec(), 42);
    assert_eq!(
        s.run(c.start(&mut f, s)),
        Ok(Event::Ready(f.firmware.features))
    );
    if c.server(L.id).is_some() {
        assert_eq!(
            s.run(c.register(&mut f, s, L.id)),
            Ok(Event::Registered {
                id: L.id,
                active: true
            })
        );
    }
    let Event::Opened(app) = s.run(c.open(&mut f, s, PROFILE.name)).unwrap() else {
        panic!()
    };
    (c, f, app)
}

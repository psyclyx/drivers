//! Host startup, inventory, settings, debug and transfer lifecycle.
mod common;
use chre::{
    Code, Controller, Error, Fault, Invalid, Key, Message, Notice, Result, State, Step,
    Unsupported,
    image::{Header, Image, Loader},
    wire::{
        Change, Connected, HostKind, Load, LoadResult, Nanoapp, Rpc, Setting, UNSPECIFIED_ENDPOINT,
        Unload,
    },
};
use chre_model::{Application, Model};
use common::{CLIENT, CONFIG, Memory, reject};
use hw::{NopHal, time::ms};
use sim::{DMA_BASE, FlatRegs, Sim};
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn ready(memory: &mut Memory) -> Controller<'_> {
    let mut ctrl = memory.attach();
    ctrl.start(&NopHal).unwrap();
    ctrl
}
fn run<'a>(
    s: &Sim<FlatRegs>,
    ctrl: &'a mut Controller<'_>,
    hub: &mut Model,
    request: Message<'_>,
) -> Result<Message<'a>> {
    s.run_within(ms(60), ctrl.execute(hub, s, request, &mut reject))
        .expect("request hung")
}
fn image(bytes: &[u8]) -> Image<'_> {
    Image {
        header: Header {
            app: 42,
            version: 6,
            flags: 4,
            hardware: 77,
            target_api: 0x0107_0000,
        },
        bytes,
    }
}
#[test]
fn startup_negotiation_and_directions() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = mem.attach();
    assert_eq!(c.state(), State::Attached);
    assert!(c.begin(&s, Message::QueryHub).is_err());
    c.start(&s).unwrap();
    assert!(c.start(&s).is_err());
    assert_eq!(c.capabilities(), None);
    peer.cfg.reliable = false;
    peer.cfg.payload = 4;
    let Message::Hub(info) = run(&s, &mut c, &mut peer, Message::QueryHub).unwrap() else {
        panic!()
    };
    assert_eq!(info.name, Some(c"Example runtime"));
    assert_eq!(info.max_message, 4);
    let platform = info.platform_id;
    assert_eq!(c.capabilities().unwrap().platform, platform);
    let small = Nanoapp::new(45, 4, 9, b"data");
    let oversized = Message::Nanoapp(Nanoapp {
        data: b"longer",
        ..small
    });
    assert_eq!(
        c.try_notify(&mut peer, &s, oversized),
        Err(Error::Invalid(Invalid::Length))
    );
    let reliable = Message::Nanoapp(Nanoapp {
        reliable: true,
        ..small
    });
    assert_eq!(
        c.begin(&s, reliable),
        Err(Error::Unsupported(Unsupported::Reliable))
    );
    assert!(c.try_notify(&mut peer, &s, Message::QueryHub).is_err());
    assert!(c.begin(&s, Message::Nanoapp(small)).is_err());
    assert!(c.begin(&s, Message::QueryTime).is_err());
    assert!(
        c.try_notify(&mut peer, &s, Message::Disconnected(UNSPECIFIED_ENDPOINT))
            .is_err()
    );
    assert!(
        c.try_notify(&mut peer, &s, Message::Nanoapp(small))
            .unwrap()
    );
    assert_eq!(peer.sent.len(), 2);
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    c.after_reset(&s);
    assert_eq!(c.capabilities(), None);
}
#[test]
fn settings_endpoints_clock_and_pulse() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.cfg.busy = 2;
    let endpoint = Connected {
        endpoint: 5,
        kind: HostKind::APP,
        package: Some(c"example"),
        attribution: Some(c"test"),
    };
    for request in [
        Message::Connected(endpoint),
        Message::Setting(Change {
            setting: Setting::MICROPHONE,
            enabled: true,
        }),
        Message::Time(-12_000_000),
        Message::DebugConfiguration(false),
        Message::NanUpdate(true),
    ] {
        s.run(c.notify(&mut peer, &s, request)).unwrap();
    }
    assert!(peer.endpoints.contains(&5));
    assert!(peer.settings[&3]);
    assert_eq!(peer.clock, Some(-12_000_000));
    assert!(
        peer.sent
            .iter()
            .enumerate()
            .all(|(index, _)| peer.request(index).client == CLIENT)
    );
    assert!(matches!(
        run(&s, &mut c, &mut peer, Message::Pulse),
        Ok(Message::PulseResponse)
    ));
    assert!(matches!(
        run(&s, &mut c, &mut peer, Message::SelfTest),
        Ok(Message::Tested(true))
    ));
    s.run(c.notify(&mut peer, &s, Message::Disconnected(5)))
        .unwrap();
    assert!(peer.endpoints.is_empty());
}
#[test]
fn inventory_metadata_and_unload_policy() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.apps.insert(
        8,
        Application {
            system: true,
            version: 9,
            permissions: 23,
            rpc: vec![Rpc {
                id: 93,
                version: 54,
            }],
            binary: vec![],
        },
    );
    let Message::Apps(list) = run(&s, &mut c, &mut peer, Message::ListApps).unwrap() else {
        panic!()
    };
    let app = list.get(0).unwrap();
    assert!(app.system);
    assert_eq!((app.id, app.version, app.permissions), (8, 9, 23));
    assert_eq!(app.rpc.get(0).unwrap().id, 93);
    for allow in [false, true] {
        let msg = Message::Unload(Unload {
            transaction: 12,
            app: 8,
            allow_system: allow,
        });
        let Message::Unloaded(result) = run(&s, &mut c, &mut peer, msg).unwrap() else {
            panic!()
        };
        assert_eq!(result.success, allow);
        assert_eq!(peer.apps.contains_key(&8), !allow);
    }
}
#[test]
fn multipart_dump_and_count_mismatch() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.debug = vec![b"part1".to_vec(), b"part2".to_vec()];
    peer.inject(CLIENT + 1, Message::DumpData(b"ignore"))
        .unwrap();
    let mut output = Vec::new();
    let mut foreign = Vec::new();
    let reply = s
        .run(c.execute(&mut peer, &s, Message::Dump, &mut |notice| {
            match notice {
                Notice::Dump(data) => output.extend_from_slice(data),
                Notice::Foreign(envelope) => foreign.push(envelope.client),
                _ => panic!(),
            }
            Code::OK
        }))
        .unwrap();
    assert!(matches!(reply,Message::DumpResult(v) if v.success&&v.count==2));
    assert_eq!(output, b"part1part2");
    assert_eq!(foreign, [CLIENT + 1]);
    peer.dump_count = Some(1);
    assert!(matches!(
        run(&s, &mut c, &mut peer, Message::Dump),
        Err(Error::Device(Fault::DumpCount))
    ));
    assert_eq!(c.state(), State::Running);
}
#[test]
fn cancellation_resumes_only_the_same_fragment() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    let binary = (0u32..2300).map(|i| i as u8).collect::<Vec<_>>();
    let mut job = Loader::new(image(&binary), 65, Loader::capacity(peer.cfg.mtu), false).unwrap();
    let trial = s.run_within(ms(1), c.load(&mut peer, &s, &mut job, &mut reject));
    assert!(trial.is_none());
    assert!(matches!(c.pending(), Some(Key::Load(65, _))));
    let mut other =
        Loader::new(image(&[0; 2300]), 65, Loader::capacity(peer.cfg.mtu), false).unwrap();
    assert!(
        s.run(c.load(&mut peer, &s, &mut other, &mut reject))
            .is_err()
    );
    s.run(c.load(&mut peer, &s, &mut job, &mut reject)).unwrap();
    assert!(job.complete());
    assert_eq!(job.offset(), binary.len());
    assert_eq!(peer.sent.len(), 3);
    assert_eq!(peer.apps[&42].binary, binary);
    for i in 0..3 {
        let Message::Load(r) = peer.request(i).message else {
            panic!()
        };
        assert_eq!(r.fragment, i as u32 + 1);
        assert_eq!(r.flags, if i == 0 { 4 } else { 0 });
        assert_eq!(r.total, if i == 0 { 2300 } else { 0 });
    }
}
#[test]
fn fragment_response_correlation_and_remote_rejection() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    for (transaction, fragment) in [(76, 2), (77, 1)] {
        peer.inject(
            CLIENT,
            Message::Loaded(LoadResult {
                transaction,
                fragment,
                success: true,
            }),
        )
        .unwrap();
    }
    let mut job = Loader::new(image(&[0x91; 33]), 76, 10, true).unwrap();
    peer.reject = Some(2);
    let mut unmatched = Vec::new();
    assert_eq!(
        s.run(c.load(&mut peer, &s, &mut job, &mut |notice| {
            let Notice::Unmatched(envelope) = notice else {
                panic!()
            };
            let Message::Loaded(result) = envelope.message else {
                panic!()
            };
            unmatched.push((result.transaction, result.fragment));
            Code::OK
        })),
        Err(Error::Device(Fault::Load(2)))
    );
    assert_eq!(job.offset(), 10);
    assert!(job.failed());
    assert!(!job.complete());
    assert_eq!(unmatched, [(76, 2), (77, 1)]);
    assert!(!peer.apps.contains_key(&42));
    assert_eq!(c.state(), State::Running);
}
#[test]
fn file_load_requires_the_empty_binary_vector() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    let load = Load {
        transaction: 9,
        app: 7,
        version: 2,
        target_api: 0x0103_0000,
        binary: &[],
        fragment: 0,
        total: 0,
        file: Some(c"example.napp"),
        flags: 0,
        early: false,
    };
    assert!(
        c.begin(
            &s,
            Message::Load(Load {
                binary: &[4],
                ..load
            })
        )
        .is_err()
    );
    assert!(
        c.begin(
            &s,
            Message::Load(Load {
                fragment: 1,
                ..load
            })
        )
        .is_err()
    );
    assert!(
        matches!(run(&s,&mut c,&mut peer,Message::Load(load)),Ok(Message::Loaded(v)) if v.success)
    );
}
#[test]
fn pending_request_survives_timeout_and_malformed_packets() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.silent = true;
    peer.cfg.busy = 1;
    c.begin(&s, Message::QueryHub).unwrap();
    assert_eq!(c.advance(&mut peer, &s, &mut reject), Ok(Step::Blocked));
    c.cancel_unsent(&s).unwrap();
    assert!(matches!(
        run(&s, &mut c, &mut peer, Message::SelfTest),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(c.pending(), Some(Key::Test));
    assert!(c.cancel_unsent(&s).is_err());
    assert!(c.begin(&s, Message::Pulse).is_err());
    assert!(c.stop(&s).is_err());
    peer.raw(&[0; 28]);
    assert!(c.advance(&mut peer, &s, &mut reject).is_err());
    peer.inject(0, Message::Tested(true)).unwrap();
    peer.inject(CLIENT, Message::Tested(false)).unwrap();
    let mut delayed = Vec::new();
    assert!(matches!(
        s.run(c.finish(&mut peer, &s, &mut |notice| {
            let Notice::Unmatched(envelope) = notice else {
                panic!()
            };
            let Message::Tested(ok) = envelope.message else {
                panic!()
            };
            delayed.push(ok);
            Code::OK
        })),
        Ok(Message::Tested(false))
    ));
    assert_eq!(delayed, [true]);
    assert_eq!(peer.sent.len(), 1);
}
#[test]
fn transport_fault_blocks_reentry() {
    let s = sim();
    let mut peer = Model::default();
    let mut mem = Memory::new();
    let mut c = ready(&mut mem);
    peer.vanish_at(2);
    assert!(matches!(
        run(&s, &mut c, &mut peer, Message::QueryHub),
        Err(Error::Gone)
    ));
    assert_eq!(c.state(), State::Failed);
    assert!(c.advance(&mut peer, &s, &mut reject).is_err());
    assert_eq!(peer.accesses, 2);
    c.after_reset(&s);
    c.start(&s).unwrap();
    assert!(matches!(
        run(&s, &mut c, &mut Model::default(), Message::QueryHub),
        Ok(Message::Hub(_))
    ));
}
#[test]
fn invalid_storage_and_send_futures() {
    let mut ignore = reject;
    let mut mem = Memory::new();
    let mut small = mem.buffers();
    small.packet = &mut [];
    assert!(Controller::new(CONFIG, small).is_err());
    let mut c = ready(&mut mem);
    let mut queue = ipc_model::Queue::new(2, 1020);
    let mut job = Loader::new(image(&[0; 128]), 1, 44, false).unwrap();
    {
        let f = c.execute(&mut queue, &NopHal, Message::Pulse, &mut ignore);
        hw::testing::assert_send(&f);
        println!("execute {}", size_of_val(&f));
    }
    {
        let f = c.finish(&mut queue, &NopHal, &mut ignore);
        hw::testing::assert_send(&f);
        println!("finish {}", size_of_val(&f));
    }
    {
        let f = c.load(&mut queue, &NopHal, &mut job, &mut ignore);
        hw::testing::assert_send(&f);
        println!("load {}", size_of_val(&f));
    }
    {
        let f = c.notify(&mut queue, &NopHal, Message::Time(-574));
        hw::testing::assert_send(&f);
        println!("notify {}", size_of_val(&f));
    }
}

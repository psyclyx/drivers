//! Application and object clients share registered physical DMA and
//! one production monitor. Cover each control access under removal.
use hw::DmaBuffer;
use qcom_qseecom::{Application, Config, Controller, Event, Method, Ownership, Profile, Server};
use qcom_qseecom_model::Firmware;
use qcom_scm_model::{
    Injection,
    fixture::{exercise, kind, sweep},
};
use qcom_smcinvoke::{
    Config as ObjectConfig, Controller as ObjectClient, Event as ObjectEvent, Slot,
};
use qcom_smcinvoke_model::{Callback, Firmware as Objects, Step};
use qtee::{
    FEATURE_QTEE_ID, FEATURE_VERSION, Operation, Status,
    app::{Format, Listener, Width},
};
use qtee_shmbridge::{Config as BridgeConfig, Controller as Bridge, Entry, Slot as Ticket};
use qtee_shmbridge_model::Model;
use scm::{
    Reply,
    bridge::Policy,
    memory::{RW, Region},
    service::{INVOKE, INVOKE_CALLBACK},
};
const PROFILE: Profile<'static> = Profile {
    name: b"source",
    width: Width::Bits64,
    ownership: Ownership::Managed,
    methods: &[Method {
        opcode: 7,
        request: 6,
        response: 5,
        format: Format::Padded,
    }],
};
const OK: ObjectEvent = ObjectEvent::Complete(Status::OK);
const L: Listener = Listener {
    blocked: false,
    context: 8,
    id: 11,
};
#[test]
fn shared_object_listener_and_seven_argument_send_over_real_scm() {
    let accesses = sweep(&async |s, plan| {
        exercise(s, plan, async |fw| {
            let mut registry = Model::default();
            let mut objects = Objects::default();
            objects.script.extend([
                Step::Automatic,
                Step::Automatic,
                Step::Listener {
                    blocked: false,
                    context: L.context,
                    id: L.id,
                },
                Step::Callback(Callback::kernel(Operation::YIELD)),
            ]);
            let mut apps = Firmware::default();
            apps.apps.insert(PROFILE.name.to_vec(), 42);
            s.with_device(|m, _| {
                m.respond_with(move |cx, r| {
                    let check = |base, size| assert!(registry.permits(Region { base, size }, RW));
                    if matches!(r.command, INVOKE | INVOKE_CALLBACK) {
                        for &[base, size] in r.words()[..r.count()].as_chunks::<2>().0 {
                            check(base, size);
                        }
                        let reply = objects.reply(cx, r);
                        if reply == Some(Reply([1, 8, 11])) {
                            apps.from_object(cx, L, b"query");
                        }
                        return reply;
                    }
                    let a = r.words();
                    match r.command.id() {
                        0x3200_0103 => check(a[0], 64),
                        0x3200_0206 => check(a[1], a[2]),
                        0x3200_0205 => {
                            check(a[2], a[3]);
                            assert_eq!(apps.reply(cx, r), Some(Reply([0, 0, 0])));
                            assert_eq!(&apps.answers[0].bytes.as_ref().unwrap()[..3], b"yes");
                            return Some(objects.listener_done(cx));
                        }
                        0x3000_0006 => {
                            for &[base, size] in a[1..7].as_chunks::<2>().0 {
                                check(base, size);
                            }
                        }
                        _ => {}
                    }
                    registry.reply(r).or_else(|| apps.reply(cx, r))
                });
            });
            let mut pages = [Ticket::EMPTY];
            let mut grants = [Entry::EMPTY];
            let mut bridge = Bridge::new(
                s.alloc(4096, 4096),
                &mut pages,
                &mut grants,
                BridgeConfig::LINUX,
            )
            .map_err(kind)?;
            bridge.start(fw, s).await.map_err(kind)?;
            let commands = bridge.allocate(s, 512).map_err(kind)?;
            let messages = s.alloc(8192, 4096);
            let mem = Region {
                base: messages.bus_addr().0,
                size: messages.len() as u64,
            };
            let grant = bridge
                .register(fw, s, mem, Policy::HOST.access, RW)
                .await
                .map_err(kind)?;
            {
                let mut clients = [Application::new(PROFILE)];
                let mut services = [Server::new(L.id, 64)];
                let mut q = Controller::new(
                    bridge.view(commands).map_err(kind)?,
                    &mut clients,
                    &mut services,
                    Config::kernel(4),
                )
                .map_err(kind)?;
                q.start(fw, s).await.map_err(kind)?;
                q.register(fw, s, L.id).await.map_err(kind)?;
                let mut handles = [Slot::EMPTY; 1];
                let mut o = ObjectClient::new(messages, &mut handles, ObjectConfig::kernel(4))
                    .map_err(kind)?;
                assert_eq!(o.start(fw, s).await.map_err(kind)?, OK);
                assert_eq!(o.open(fw, s, FEATURE_VERSION).await.map_err(kind)?, OK);
                let h = o.object(0).map_err(kind)?.unwrap();
                let ObjectEvent::Listener(l) =
                    o.feature(fw, s, h, FEATURE_QTEE_ID).await.map_err(kind)?
                else {
                    panic!()
                };
                assert_eq!(q.from_object(s, l).map_err(kind)?, Event::Listener(L));
                let mut request = [0; 64];
                q.listener(&mut request).map_err(kind)?;
                assert_eq!(&request[..5], b"query");
                let Event::Object(reply) = q.answer(fw, s, Some(b"yes")).await.map_err(kind)?
                else {
                    panic!()
                };
                assert_eq!(
                    o.listener_done(fw, s, reply).await.map_err(kind)?,
                    ObjectEvent::Yield
                );
                assert_eq!(o.drive(fw, s).await.map_err(kind)?, OK);
                assert_eq!(o.version().map_err(kind)?.patch(), 7);
                assert_eq!(o.release(fw, s, h).await.map_err(kind)?, OK);
                assert_eq!(o.stop(fw, s).await.map_err(kind)?, OK);
                let Event::Opened(app) = q.open(fw, s, PROFILE.name).await.map_err(kind)? else {
                    panic!()
                };
                s.with_device(|m, _| {
                    m.inject(Injection::Busy);
                    m.inject(Injection::Interrupt(41));
                });
                assert_eq!(
                    q.send(fw, s, app, 7, b"hi").await.map_err(kind)?,
                    Event::Response(5)
                );
                let mut answer = [0; 5];
                q.response(&mut answer).map_err(kind)?;
                assert_eq!(answer, [7, 0, 0, 0, b'h']);
                q.close(fw, s, app).await.map_err(kind)?;
                q.deregister(fw, s, L.id).await.map_err(kind)?;
                q.stop(s).map_err(kind)?;
            }
            bridge.deregister(fw, s, grant).await.map_err(kind)?;
            bridge.free(s, commands).map_err(kind)?;
            bridge.stop(fw, s).await.map_err(kind)
        })
        .await
    });
    println!("{accesses} monitor accesses");
    assert_eq!(accesses, 46);
}

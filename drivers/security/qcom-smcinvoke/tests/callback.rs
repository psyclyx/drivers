//! Kernel mapping, asynchronous releases and authorized callback dispatch.
mod common;
use common::{DONE, open};
use hw::time::ms;
use qcom_smcinvoke::{Binding, Call, Event, Listener, References, Slot, State};
use qcom_smcinvoke_model::{
    Callback,
    Reference::{self, Id, Input},
    Step,
};
use qtee::{Class, FEATURE_VERSION, Mapping, Object, Operation, Status};
use sim::{DMA_BASE, FlatRegs, Sim};
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(8), DMA_BASE)
}
const REGION: Mapping = Mapping {
    base: 0x0020_0000,
    size: 8192,
    permissions: 6,
};
#[test]
fn kernel_mapping_tracks_object_and_map_holds_separately() {
    let s = world();
    let mut slots = [Slot::EMPTY; 3];
    let (mut c, mut f, service) = open(&s, &mut slots);
    let region = c.bind_region(REGION).unwrap();
    f.firmware.script.extend([
        Step::Callback(Callback::map(0)),
        Step::release(vec![Input(0)]),
    ]);
    let call = Call {
        objects: &[Some(region)],
        ..Call::default()
    };
    assert_eq!(
        s.run(c.invoke(&mut f, &s, service, Operation(8), call)),
        Ok(DONE)
    );
    let answer = &f.firmware.answers[0];
    assert_eq!(answer.status, Status::OK);
    assert_eq!(Mapping::read(&answer.values[0][..]), Ok(REGION));
    assert_eq!(answer.values[0].len(), 20);
    let map = answer.objects[0];
    assert_eq!(
        c.bindings().last().unwrap().2,
        References { object: 0, maps: 1 }
    );
    assert!(c.unbind(region).is_err());
    f.firmware.script.push_back(Step::release(vec![Id(map)]));
    assert_eq!(
        s.run(c.invoke(&mut f, &s, service, Operation(12), Call::default())),
        Ok(DONE)
    );
    c.unbind(region).unwrap();
    assert_eq!(s.run(c.release(&mut f, &s, service)), Ok(DONE));
    assert_eq!(s.run(c.stop(&mut f, &s)), Ok(DONE));
}
#[test]
fn denied_mapping_cannot_disclose_a_physical_address() {
    let s = world();
    let mut slots = [Slot::EMPTY; 4];
    let (mut c, mut f, service) = open(&s, &mut slots);
    for invalid in [
        Mapping {
            permissions: 7,
            ..REGION
        },
        Mapping { size: 7, ..REGION },
        Mapping {
            base: DMA_BASE.0,
            ..REGION
        },
    ] {
        assert!(c.bind_region(invalid).is_err());
    }
    let region = c.bind_region(REGION).unwrap();
    assert!(c.bind_region(REGION).is_err());
    let server = c.bind(16).unwrap();
    let short = Callback {
        output: vec![15],
        ..Callback::map(0)
    };
    f.firmware.script.extend([
        Step::Callback(short),
        Step::Callback(Callback::map(1)),
        Step::release(vec![Input(0), Input(1)]),
    ]);
    let args = Call {
        objects: &[Some(region), Some(server)],
        ..Call::default()
    };
    assert_eq!(
        s.run(c.invoke(&mut f, &s, service, Operation(9), args)),
        Ok(DONE)
    );
    for (reply, error) in f
        .firmware
        .answers
        .iter()
        .zip([Status::SIZE_OUT, Status::BAD_OBJECT])
    {
        assert_eq!(reply.status, error);
        assert!(reply.values[0].iter().all(|&b| b == 0));
        assert_eq!(reply.objects, [Object::NULL]);
    }
    c.unbind(server).unwrap();
    c.unbind(region).unwrap();
}
#[test]
fn callback_buffers_validate_before_answer() {
    let s = world();
    let mut slots = [Slot::EMPTY; 3];
    let (mut c, mut f, service) = open(&s, &mut slots);
    let cb = c.bind(16).unwrap();
    let mut request = Callback::new(Input(0), Operation(44));
    request.input.push(b"request".to_vec());
    request.output.push(16);
    f.firmware
        .script
        .extend([Step::Callback(request), Step::release(vec![Input(0)])]);
    let call = Call {
        objects: &[Some(cb)],
        ..Call::default()
    };
    assert_eq!(
        s.run(c.invoke(&mut f, &s, service, Operation(8), call)),
        Ok(Event::Callback {
            handle: cb,
            operation: Operation(44)
        })
    );
    assert_eq!(c.state(), State::Callback);
    assert_eq!(c.callback_size(Class::Input, 0), Ok(7));
    assert_eq!(c.callback_size(Class::Output, 0), Ok(16));
    assert!(c.callback_input(0, &mut [0; 6]).is_err());
    let mut input = [0; 7];
    c.callback_input(0, &mut input).unwrap();
    assert_eq!(&input, b"request");
    assert!(c.callback_object(0).is_err());
    assert!(c.unbind(cb).is_err());
    assert!(s.run(c.answer(&mut f, &s, &[&[0; 17]], &[])).is_err());
    assert!(s.run(c.answer(&mut f, &s, &[], &[])).is_err());
    assert!(s.run(c.reject(&mut f, &s, Status::OK)).is_err());
    assert_eq!(c.state(), State::Callback);
    assert_eq!(s.run(c.answer(&mut f, &s, &[b"result"], &[])), Ok(DONE));
    assert_eq!(f.firmware.answers[0].values, [b"result"]);
    assert!(c.callback_input(0, &mut input).is_err());
    c.unbind(cb).unwrap();
}
#[test]
fn callback_receives_and_returns_live_objects() {
    let s = world();
    let mut slots = [Slot::EMPTY; 4];
    let (mut c, mut f, service) = open(&s, &mut slots);
    let cb = c.bind(16).unwrap();
    let region = c.bind_region(REGION).unwrap();
    let mut request = Callback::new(Input(0), Operation(45));
    request.objects.push(Input(1));
    request.returned = 1;
    let offer = Call {
        objects: &[Some(cb), Some(region)],
        ..Call::default()
    };
    f.firmware.script.extend([
        Step::Callback(request),
        Step::release(vec![Input(0), Input(1), Reference::Callback(0, 0)]),
    ]);
    let event = s
        .run(c.invoke(&mut f, &s, service, Operation(9), offer))
        .unwrap();
    assert!(matches!(event, Event::Callback { .. }));
    assert_eq!(c.callback_object(0), Ok(Some(region)));
    assert_eq!(s.run(c.answer(&mut f, &s, &[], &[Some(region)])), Ok(DONE));
    assert_eq!(
        f.firmware.answers[0].objects[0],
        f.firmware.commands[2].objects[1]
    );
    c.unbind(cb).unwrap();
    c.unbind(region).unwrap();
}
#[test]
fn callback_can_receive_a_restricted_remote_reference() {
    let s = world();
    let mut slots = [Slot::EMPTY; 4];
    let (mut c, mut f, service) = open(&s, &mut slots);
    let cb = c.bind(16).unwrap();
    let mut req = Callback::new(Input(0), Operation(46));
    req.objects.push(Reference::New(FEATURE_VERSION));
    f.firmware
        .script
        .extend([Step::Callback(req), Step::release(vec![Input(0)])]);
    let call = Call {
        objects: &[Some(cb)],
        ..Call::default()
    };
    assert!(matches!(
        s.run(c.invoke(&mut f, &s, service, Operation(8), call)),
        Ok(Event::Callback { .. })
    ));
    let child = c.callback_object(0).unwrap().unwrap();
    assert_eq!(s.run(c.reject(&mut f, &s, Status::UNAVAILABLE)), Ok(DONE));
    assert_eq!(f.firmware.answers[0].status, Status::UNAVAILABLE);
    assert_eq!(s.run(c.feature(&mut f, &s, child, 10)), Ok(DONE));
    assert_eq!(s.run(c.release(&mut f, &s, child)), Ok(DONE));
}
#[test]
fn unauthorized_callback_and_repeated_reference_accounting() {
    let s = world();
    let mut slots = [Slot::EMPTY; 3];
    let (mut c, mut f, service) = open(&s, &mut slots);
    let cb = c.bind(16).unwrap();
    let unknown = Callback::new(Input(0), Operation(803));
    let absent = Callback::new(Id(Object::host(45, 4).unwrap()), Operation(44));
    let retain = Callback::new(Input(0), Operation::RETAIN);
    let mut release = Callback::new(Input(0), Operation::RELEASE);
    release.releases = vec![Input(0)];
    f.firmware.script.extend([
        Step::Callback(unknown),
        Step::Callback(absent),
        Step::Callback(retain),
        Step::Callback(release),
        Step::release(vec![Input(1)]),
    ]);
    let call = Call {
        objects: &[Some(cb), Some(cb)],
        ..Call::default()
    };
    assert_eq!(
        s.run(c.invoke(&mut f, &s, service, Operation(9), call)),
        Ok(DONE)
    );
    let result: Vec<_> = f.firmware.answers.iter().map(|a| a.status).collect();
    assert_eq!(
        result,
        [Status::INVALID, Status::BAD_OBJECT, Status::OK, Status::OK]
    );
    c.unbind(cb).unwrap();
}
#[test]
fn yield_bounded_sleep_and_listeners_resume_in_order() {
    let s = world();
    let mut slots = [Slot::EMPTY; 3];
    let (mut c, mut f, service) = open(&s, &mut slots);
    let sleep = |n: u32| {
        Step::Callback(Callback {
            input: vec![n.to_le_bytes().to_vec()],
            ..Callback::kernel(Operation::SLEEP)
        })
    };
    f.firmware.script.extend([
        Step::Callback(Callback::kernel(Operation::YIELD)),
        sleep(4),
        sleep(9),
        Step::Listener {
            blocked: true,
            context: 7,
            id: 12,
        },
        Step::Listener {
            blocked: false,
            context: 7,
            id: 12,
        },
        Step::Callback(Callback::kernel(Operation::YIELD)),
        Step::result(Status::OK),
    ]);
    assert_eq!(
        s.run(c.invoke(&mut f, &s, service, Operation(12), Call::default())),
        Ok(Event::Yield)
    );
    assert!(c.cancel(&s).is_err());
    let start = s.now();
    let first = s.run_within(ms(50), c.drive(&mut f, &s)).unwrap().unwrap();
    assert_eq!(
        first,
        Event::Listener(Listener {
            blocked: true,
            context: 7,
            id: 12
        })
    );
    assert_eq!(s.now() - start, ms(4));
    assert_eq!(f.firmware.answers[2].status, Status::TIMEOUT);
    let reply = f.with_bus(qcom_smcinvoke_model::Firmware::listener_done);
    assert_eq!(
        s.run(c.listener_done(&mut f, &s, reply)),
        Ok(Event::Listener(Listener {
            blocked: false,
            context: 7,
            id: 12
        }))
    );
    let reply = f.with_bus(qcom_smcinvoke_model::Firmware::listener_done);
    assert_eq!(s.run(c.listener_done(&mut f, &s, reply)), Ok(Event::Yield));
    assert_eq!(s.run(c.drive(&mut f, &s)), Ok(DONE));
}
#[test]
fn alias_return_and_unknown_async_release() {
    let s = world();
    let mut slots = [Slot::EMPTY; 3];
    let (mut c, mut f, service) = open(&s, &mut slots);
    let cb = c.bind(16).unwrap();
    f.firmware.script.push_back(Step::Finish {
        status: Status::OK,
        values: vec![],
        objects: vec![Input(0)],
        releases: vec![Input(0)],
    });
    let args = Call {
        objects: &[Some(cb)],
        ..Call::default()
    };
    assert_eq!(
        s.run(c.invoke(&mut f, &s, service, Operation(11), args)),
        Ok(DONE)
    );
    assert_eq!(c.object(0), Ok(Some(cb)));
    assert_eq!(c.bindings().last().unwrap().1, Binding::Callback(16));
    c.unbind(cb).unwrap();
    f.firmware
        .script
        .push_back(Step::release(vec![Id(Object::host(16, 2).unwrap())]));
    assert!(
        s.run(c.invoke(&mut f, &s, service, Operation(12), Call::default()))
            .is_err()
    );
    assert_eq!(c.state(), State::Failed);
}

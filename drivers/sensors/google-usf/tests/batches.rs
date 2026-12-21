//! Compound notifications and transaction ordering under adversarial inputs.
mod common;
use common::Memory;
use flatbuffers::{Builder, Field};
use google_usf::{
    Answer, Binary32, Command, Config, Error, Fault, MAX_DEPTH, Mode, Notice, Sampling, Sensor,
    State, Step, Unsupported,
    wire::{self, Event, Fragment, Key, Reply},
};
use google_usf_model::{Descriptor, Model, Row, report};
use hw::NopHal;

fn event() -> Vec<u8> {
    let mut bytes = vec![0; 128];
    let len = Event {
        kind: wire::FIFO_HEAD,
        payload: None,
    }
    .encode(&mut bytes)
    .unwrap();
    bytes.truncate(len);
    bytes
}
fn batch<const N: usize>(children: [&[u8]; N]) -> Vec<u8> {
    let mut bytes = vec![0; 4096];
    let len = wire::batch(&mut bytes, &children).unwrap();
    bytes.truncate(len);
    bytes
}
fn start() -> Command<'static> {
    Command::Start(
        Sensor { handle: 7, kind: 3 },
        Sampling::new(Mode::Continuous, 42, 9_000_000),
    )
}
fn peer() -> Model {
    let mut hub = Model::default();
    hub.silent = true;
    hub.add(Descriptor::new(7, 3, c"Proximity"));
    hub
}
fn accepted(key: Key, id: u32) -> Vec<u8> {
    let mut data = [0; 48];
    let mut writer = Builder::new(&mut data);
    let root = writer.table(&[Field::U32(id)]).unwrap();
    let payload = writer.finish(root).unwrap();
    let mut bytes = vec![0; 160];
    let n = Reply {
        key,
        status: 0,
        payload: Some(payload),
    }
    .encode(&mut bytes)
    .unwrap();
    bytes.truncate(n);
    bytes
}
fn compact(client: u32, id: u32) -> Vec<u8> {
    let r = report(
        client,
        id,
        3,
        &[Row {
            stamp: 66,
            accuracy: 1,
            values: &[Binary32::default()],
        }],
    );
    let mut bytes = vec![0; 128];
    let n = wire::compact(&mut bytes, &r).unwrap();
    bytes.truncate(n);
    bytes
}
#[test]
fn install_before_the_following_sample_and_isolate_duplicates() {
    let mut memory = Memory::new();
    let mut ctrl = memory.attach(Config::LINUX);
    ctrl.start(&NopHal).unwrap();
    let key = ctrl.begin(&NopHal, start()).unwrap();
    let mut hub = peer();
    let resp = accepted(key, 1);
    let data = compact(42, 1);
    let async_events = batch([event().as_slice(), &data, &resp]);
    let packet = batch([data.as_slice(), &resp, &async_events, &compact(43, 1)]);
    hub.inject(&packet).unwrap();
    let mut observed = vec![];
    let mut dispatch = |msg: Notice<'_>| {
        observed.push(match msg {
            Notice::Event(ev) => {
                assert_eq!(ev.kind, wire::FIFO_HEAD);
                "event"
            }
            Notice::Samples(None, _) => "unclaimed",
            Notice::Samples(Some(owner), grid) => {
                assert!(owner.matches(grid));
                "owned"
            }
            Notice::Unmatched(_) => "duplicate",
            _ => panic!(),
        });
    };
    assert_eq!(
        ctrl.advance(&mut hub, &NopHal, &mut dispatch),
        Ok(Step::Sent)
    );
    assert_eq!(
        ctrl.advance(&mut hub, &NopHal, &mut dispatch),
        Ok(Step::Ready)
    );
    assert_eq!(
        ctrl.advance(&mut hub, &NopHal, &mut dispatch),
        Ok(Step::Ready)
    );
    assert_eq!(
        observed,
        ["unclaimed", "event", "owned", "duplicate", "unclaimed"]
    );
    assert!(matches!(ctrl.complete(&NopHal), Ok(Answer::Sampling(_))));
    assert_eq!(ctrl.subscriptions().count(), 1);
    assert_eq!(ctrl.pending(), None);
}
#[test]
fn malformed_suffix_retains_acknowledged_state() {
    let mut memory = Memory::new();
    let mut ctrl = memory.attach(Config::LINUX);
    ctrl.start(&NopHal).unwrap();
    let key = ctrl.begin(&NopHal, start()).unwrap();
    let mut hub = peer();
    hub.raw(&batch([&accepted(key, 9), &[0; 4]]));
    ctrl.advance(&mut hub, &NopHal, &mut |_| {}).unwrap();
    assert!(ctrl.advance(&mut hub, &NopHal, &mut |_| {}).is_err());
    assert_eq!(ctrl.state(), State::Replied);
    assert_eq!(ctrl.pending(), Some(key));
    let Answer::Sampling(token) = ctrl.complete(&NopHal).unwrap() else {
        panic!()
    };
    assert_eq!(token.id(), 9);
    let second = ctrl.begin(&NopHal, start()).unwrap();
    hub.raw(&accepted(second, 9));
    ctrl.advance(&mut hub, &NopHal, &mut |_| {}).unwrap();
    assert_eq!(
        ctrl.advance(&mut hub, &NopHal, &mut |_| {}),
        Err(Error::Device(Fault::Sampling))
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(ctrl.subscriptions().count(), 0);
    assert_eq!(ctrl.quarantined().collect::<Vec<_>>(), [token]);
}
#[test]
fn limit_depth_and_total_alias_work() {
    for limited in [false, true] {
        let mut memory = Memory::new();
        let config = Config {
            budget: if limited { 3 } else { 200 },
            ..Config::LINUX
        };
        let mut ctrl = memory.attach(config);
        ctrl.start(&NopHal).unwrap();
        let mut hub = peer();
        let one = event();
        let mut packet = batch([one.as_slice(); 3]);
        if !limited {
            for _ in 0..MAX_DEPTH {
                packet = batch([&packet]);
            }
        }
        hub.raw(&packet);
        let mut count = 0;
        assert_eq!(
            ctrl.advance(&mut hub, &NopHal, &mut |_| count += 1),
            Err(Error::Device(Fault::Budget))
        );
        assert_eq!(count, if limited { 2 } else { 0 });
        assert_eq!(ctrl.state(), State::Running);
    }
}
#[test]
fn batch_with_fragments_and_nested_fragment_rejection() {
    let mut memory = Memory::new();
    let mut ctrl = memory.attach(Config::LINUX);
    ctrl.start(&NopHal).unwrap();
    let mut hub = peer();
    let data = event();
    let part = |offset: usize, bytes: &[u8], total: usize| {
        let mut buf = vec![0; 512];
        let n = Fragment {
            offset: offset as u32,
            total: total as u32,
            bytes,
        }
        .encode(&mut buf)
        .unwrap();
        buf.truncate(n);
        buf
    };
    let first = part(0, &data[..20], data.len());
    let last = part(20, &data[20..], data.len());
    hub.raw(&batch([&first, &last]));
    let mut seen = 0;
    assert_eq!(
        ctrl.advance(&mut hub, &NopHal, &mut |_| seen += 1),
        Ok(Step::Received)
    );
    assert_eq!(seen, 1);
    assert_eq!(ctrl.buffered(), 0);
    hub.raw(&part(0, &first, first.len()));
    assert_eq!(
        ctrl.advance(&mut hub, &NopHal, &mut |_| {}),
        Err(Error::Unsupported(Unsupported::Nested))
    );
}

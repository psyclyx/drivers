//! Paired USF queues, independent fragment ordering and live clock samples.
mod common;
use aoc_channel::{Channel, Controller as Mux, Endpoint, Flow, MAX_PACKET, MAX_PAYLOAD, Slot};
use aoc_channel_model::Model as Service;
use aoc_command::clock::Stamp;
use common::Memory;
use google_usf::{
    Answer, ClockPair, Command, Config, Controller, Error, Invalid, Lane, Mode, Notice, Sampling,
    Sensor, Step,
    wire::{Event, Fragment},
};
use google_usf_model::{Descriptor, Model as Hub};
use hw::{NopHal, dma::HostDma, testing::ZeroMmio};
use ipc::Packet;
use sim::{DMA_BASE, FlatRegs, Sim};

const SENSOR: Sensor = Sensor { handle: 7, kind: 3 };
const QUIET: Sampling = Sampling {
    non_wake: true,
    ..Sampling::new(Mode::OnChange, 35, 0)
};

#[test]
fn paired_numbered_services() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut peer = Service::default();
    let mut hub = Hub::default();
    hub.add(Descriptor::new(SENSOR.handle, SENSOR.kind, c"Proximity"));
    let flow = Flow::linux(2).unwrap();
    let mut primary = [Slot::<MAX_PAYLOAD>::EMPTY; 4];
    let mut secondary = primary;
    let mut channels = [
        Channel::new(&mut primary, flow).unwrap(),
        Channel::new(&mut secondary, flow).unwrap(),
    ];
    let mut scratch = [0; MAX_PACKET];
    let mut mux = Mux::new(aoc_channel::Config::LINUX, &mut scratch, &mut channels).unwrap();
    mux.start(&s).unwrap();
    let wake = Endpoint::USF;
    let quiet = wake.sibling();
    let first = s.run(mux.open(&mut peer.link(wake), &s, wake, 0)).unwrap();
    let second = s
        .run(mux.open(&mut peer.link(quiet), &s, quiet, 1))
        .unwrap();
    assert_ne!(first, second);

    let mut memory = Memory::new();
    let mut other = [0; 4096];
    let mut c = Controller::paired(Config::LINUX, 19, memory.buffers(), &mut other).unwrap();
    c.start(&s).unwrap();
    let mut command = Command::Start(SENSOR, QUIET);
    for count in 0..2 {
        assert_eq!(command.lane(), Lane::NonWake);
        let key = c.begin(&s, command).unwrap();
        assert_eq!(c.pending_lane(), Some(Lane::NonWake));
        {
            let mut link = peer.link(wake);
            let mut port = mux.port(&mut link, &s, first).unwrap();
            assert_eq!(
                c.advance_on(&mut port, &s, Lane::Wake, &mut |_| {})
                    .unwrap(),
                Step::Idle
            );
        }
        assert_eq!(peer.sent.len(), 0);
        {
            let mut link = peer.link(quiet);
            let mut port = mux.port(&mut link, &s, second).unwrap();
            assert_eq!(
                c.advance_on(&mut port, &s, Lane::NonWake, &mut |_| {})
                    .unwrap(),
                Step::Sent
            );
        }
        let (ep, id, request) = peer.sent.pop().unwrap();
        assert_eq!((ep, id), (quiet, second));
        assert!(hub.try_send(&request).unwrap());
        let mut packet = [0; MAX_PAYLOAD];
        let n = hub.try_recv(&mut packet).unwrap().unwrap();
        // Matching keys on the other logical connection do not complete
        // this transaction.
        assert!(peer.deliver(wake, first, false, &packet[..n]));
        assert!(peer.deliver(quiet, second, true, &packet[..n]));
        {
            let mut link = peer.link(wake);
            let mut port = mux.port(&mut link, &s, first).unwrap();
            let mut stale = None;
            let step = c
                .advance_on(&mut port, &s, Lane::Wake, &mut |n| {
                    if let Notice::Unmatched(reply) = n {
                        stale = Some(reply.key);
                    }
                })
                .unwrap();
            assert_eq!((step, stale), (Step::Received, Some(key)));
            assert_eq!(c.pending(), Some(key));
        }
        let mut link = peer.link(quiet);
        let mut port = mux.port(&mut link, &s, second).unwrap();
        let answer = s.run(c.finish(&mut port, &s, &mut |_| {})).unwrap();
        if count == 0 {
            let Answer::Sampling(token) = answer else {
                panic!()
            };
            assert!(hub.reporters[&token.id()].quiet);
            assert_eq!(token.lane(), Lane::NonWake);
            command = Command::Stop(token);
        } else {
            assert!(matches!(answer, Answer::Ack));
        }
    }
    assert_eq!(c.subscriptions().count(), 0);
    c.stop(&s).unwrap();
    s.run(mux.close(&mut peer.link(quiet), &s, second)).unwrap();
    s.run(mux.close(&mut peer.link(wake), &s, first)).unwrap();
    mux.stop(&s).unwrap();
}

fn fragment(hub: &mut Hub, data: &[u8], offset: usize, n: usize) {
    let mut packet = [0; 256];
    let part = Fragment {
        total: data.len() as u32,
        offset: offset as u32,
        bytes: &data[offset..offset + n],
    };
    let len = part.encode(&mut packet).unwrap();
    hub.raw(&packet[..len]);
}
#[test]
fn interleaved_fragments_survive_endpoint_switches() {
    let mut memory = Memory::new();
    let mut other = [0; 4096];
    let mut c = Controller::paired(Config::LINUX, 2, memory.buffers(), &mut other).unwrap();
    c.start(&NopHal).unwrap();
    let (mut primary, mut secondary) = (Hub::default(), Hub::default());
    let mut data = [0; 192];
    for (hub, id, cut) in [(&mut primary, 1, 12), (&mut secondary, 3, 25)] {
        let n = Event {
            kind: id,
            payload: Some(&[id as u8; 25]),
        }
        .encode(&mut data)
        .unwrap();
        fragment(hub, &data[..n], 0, cut);
        fragment(hub, &data[..n], cut, n - cut);
    }
    let mut seen = Vec::new();
    let mut sink = |notice: Notice<'_>| {
        if let Notice::Event(event) = notice {
            seen.push((event.kind, event.payload.unwrap()[0]));
        }
    };
    c.advance_on(&mut primary, &NopHal, Lane::Wake, &mut sink)
        .unwrap();
    c.advance_on(&mut secondary, &NopHal, Lane::NonWake, &mut sink)
        .unwrap();
    assert_eq!(c.buffered_on(Lane::Wake), Ok(12));
    assert_eq!(c.buffered_on(Lane::NonWake), Ok(25));
    c.advance_on(&mut secondary, &NopHal, Lane::NonWake, &mut sink)
        .unwrap();
    c.advance_on(&mut primary, &NopHal, Lane::Wake, &mut sink)
        .unwrap();
    assert_eq!(seen, [(3, 3), (1, 1)]);
    assert_eq!(c.buffered_on(Lane::Wake), Ok(0));
    assert_eq!(c.buffered_on(Lane::NonWake), Ok(0));
    c.after_reset(&NopHal);
    assert_eq!(c.pending_lane(), None);
}
#[test]
fn single_port_compatibility_and_explicit_override() {
    let mut memory = Memory::new();
    let mut c = memory.attach(Config::LINUX);
    c.start(&NopHal).unwrap();
    let cmd = Command::Start(SENSOR, QUIET);
    assert_eq!(
        c.begin_on(&NopHal, Lane::NonWake, cmd),
        Err(Error::Invalid(Invalid::Lane))
    );
    c.begin(&NopHal, cmd).unwrap();
    assert_eq!(c.pending_lane(), Some(Lane::Wake));
    c.cancel_unsent(&NopHal).unwrap();
    let mut other = [0; 1024];
    let mut c = Controller::paired(Config::LINUX, 2, memory.buffers(), &mut other).unwrap();
    c.start(&NopHal).unwrap();
    c.begin_on(&NopHal, Lane::Wake, cmd).unwrap();
    assert_eq!(c.pending_lane(), Some(Lane::Wake));
}
#[test]
fn live_clock_and_fixed_coefficient() {
    let mut bytes = [0; 4096];
    google_aoc_model::Layout::new(&[google_aoc_model::duplex(
        Endpoint::USF.name(),
        google_aoc::Kind::Queue,
        256,
        2,
    )])
    .publish(&mut bytes);
    bytes[132..140].copy_from_slice(&(-10_i64).to_le_bytes());
    let mut aoc = google_aoc::Controller::new(
        ZeroMmio,
        HostDma::new(bytes, DMA_BASE),
        google_aoc::Config::LINUX,
    )
    .unwrap();
    aoc.handoff(&NopHal, 0).unwrap();
    let stamp = aoc
        .correlate(&NopHal, 2, || (49_151_990, 1_300_000_000))
        .unwrap();
    assert_eq!(stamp.ticks, 24_576_000);
    let pair = ClockPair::from_aoc_24m576(stamp).unwrap();
    assert_eq!(pair.hub_ns, 1_000_000_125);
    assert_eq!(pair.to_host(pair.hub_ns + 10), Some(1_300_000_010));
    assert_eq!(
        ClockPair::from_aoc_24m576(Stamp {
            ticks: u64::MAX,
            host_ns: 0
        }),
        None
    );
}

#[test]
fn both_fragment_streams_are_revoked_on_peer_loss() {
    let mut memory = Memory::new();
    let mut quiet = [0xcc; 4096];
    let mut c = Controller::paired(Config::LINUX, 7, memory.buffers(), &mut quiet).unwrap();
    c.start(&NopHal).unwrap();
    let (mut primary, mut secondary) = (Hub::default(), Hub::default());
    for (lane, p) in [(Lane::Wake, &mut primary), (Lane::NonWake, &mut secondary)] {
        let data = [0xbb; 50];
        fragment(p, &data, 0, 16);
        fragment(p, &data, 16, 34);
        c.advance_on(p, &NopHal, lane, &mut |_| {}).unwrap();
        assert_eq!(c.buffered_on(lane), Ok(16));
    }
    let mut replacement = ipc_model::Boot::new(Hub::default(), 1);
    assert_eq!(
        c.advance_on(&mut replacement, &NopHal, Lane::NonWake, &mut |_| panic!()),
        Err(Error::Gone)
    );
    assert!(c.start(&NopHal).is_err());
    c.after_reset(&NopHal);
    c.start(&NopHal).unwrap();
    for (lane, p) in [(Lane::Wake, &mut primary), (Lane::NonWake, &mut secondary)] {
        assert_eq!(c.buffered_on(lane), Ok(0));
        // Deliberately inject an orphaned continuation on the fresh link.
        assert!(c.advance_on(p, &NopHal, lane, &mut |_| panic!()).is_err());
        assert_eq!(c.buffered_on(lane), Ok(0));
    }
    c.lost(&NopHal);
    assert!(quiet.iter().all(|&b| b == 0));
}

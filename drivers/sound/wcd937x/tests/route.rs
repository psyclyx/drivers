//! From active WCD signals to a complete SoundWire schedule.
mod common;
use common::{links, port};
use proptest::prelude::*;
use qcom_swr::{Clock, PortTiming, Table};
use soundwire::{Direction, Mapping, Path, Port, Protocol, Request, Timing};
use wcd937x::{Binding, Channel, Error, Invalid, Routes, Signals};

fn channel(signal: Signals, bit: u8, target: u8) -> Channel {
    Channel {
        binding: Binding {
            signal,
            port: port(),
            channel: bit,
        },
        target,
        rate: u32::from(target) * 1000,
    }
}
fn channels() -> [Channel; 4] {
    [
        channel(Signals::LEFT, 1, 10),
        channel(Signals::ADC1, 3, 2),
        channel(Signals::RIGHT, 5, 33),
        channel(Signals::DMIC2, 6, 4),
    ]
}
#[test]
fn direction_selects_the_link_and_each_signal_has_its_own_vote() {
    let links = links();
    let mut bindings = [Binding::EMPTY; 2];
    let mut requests = [Request::EMPTY; 3];
    let map = channels();
    let signals = Signals::ADC1 | Signals::DMIC2;
    let n = links
        .requests(signals, &map, false, &mut requests, &mut bindings)
        .unwrap();
    assert_eq!(n, 2);
    assert_eq!(bindings, [map[1].binding, map[3].binding]);
    assert!(
        requests[..n]
            .iter()
            .all(|r| r.device == links.tx && r.direction == Direction::Capture && !r.prepare)
    );
    assert_eq!(requests[0].channels, 8);
    assert_eq!(requests[1].channels, 64);
    assert_eq!((requests[0].rate, requests[1].rate), (2000, 4000));
    assert_eq!(requests[n], Request::EMPTY);
    let n = links
        .requests(Signals::RIGHT, &map, true, &mut requests, &mut bindings)
        .unwrap();
    assert_eq!(n, 1);
    assert_eq!(requests[0].device, links.rx);
    assert!(requests[0].prepare);
    assert_eq!(requests[0].direction, Direction::Playback);
}

#[test]
fn remapped_target_reaches_the_digital_input() {
    let links = links();
    let mut bindings = [Binding::EMPTY; 2];
    let mut requests = [Request::EMPTY; 2];
    let mut map = channels();
    map[1].target = 66;
    let signals = Signals::ADC1 | Signals::DMIC2;
    let n = links
        .requests(signals, &map, false, &mut requests, &mut bindings)
        .unwrap();
    let manager = Port::new(4).unwrap();
    let table = Table {
        mappings: &[
            Mapping {
                target: 66,
                port: manager,
                channels: 2,
            },
            Mapping {
                target: 4,
                port: manager,
                channels: 8,
            },
        ],
        ports: &[PortTiming {
            port: manager,
            protocol: Protocol::Pdm,
            timing: Timing::new(8, 1),
        }],
        devices: &[],
    };
    let mut paths = [Path::EMPTY; 2];
    let schedule = Clock::Mhz9p6
        .layout(&requests[..n])
        .unwrap()
        .schedule(table, &mut paths)
        .unwrap();
    let routes = Routes {
        schedule,
        bindings: &bindings[..n],
    };
    routes.check(links.tx, Direction::Capture, signals).unwrap();
    assert_eq!(routes.manager(links.tx, Signals::ADC1), Some((manager, 1)));
    assert_eq!(routes.manager(links.tx, Signals::DMIC2), Some((manager, 3)));
    assert_eq!(routes.manager(links.tx, Signals::RIGHT), None);
    assert_eq!(routes.manager(links.rx, Signals::ADC1), None);
}

#[test]
fn missing_ambiguous_duplicate_mixed_or_undersized() {
    let links = links();
    let mut bindings = [Binding::EMPTY; 2];
    let mut requests = [Request::EMPTY; 2];
    let err = Err(Error::Invalid(Invalid::Route));
    let check = |signals, table: &[Channel], n: usize, m: usize| {
        links.requests(
            signals,
            table,
            false,
            &mut [Request::EMPTY; 2][..n],
            &mut [Binding::EMPTY; 2][..m],
        )
    };
    let signals = Signals::ADC1 | Signals::DMIC2;
    for (n, m) in [(1, 2), (2, 1)] {
        assert_eq!(check(signals, &channels(), n, m), err);
    }
    for selected in [
        Signals::NONE,
        Signals::AUX,
        Signals::ADC2,
        Signals::LEFT | Signals::ADC1,
    ] {
        assert_eq!(
            links.requests(selected, &channels(), false, &mut requests, &mut bindings),
            err
        );
    }
    for malformed in [
        channel(Signals::DMIC2, 3, 1),
        channel(Signals::DMIC2, 8, 1),
        channel(Signals::ADC1, 5, 1),
        channel(signals, 5, 1),
    ] {
        assert_eq!(check(signals, &[channels()[1], malformed], 2, 2), err);
    }
}

proptest! {
    #[test]
    fn every_capture_subset_has_unique_requests(mask in 1u16..=1023){
        let mut bindings=[Binding::EMPTY;10];
        let mut requests=[Request::EMPTY;10];
        let map=core::array::from_fn::<_,10,_>(|i|Channel{
            binding:Binding{signal:Signals(1<<(i+6)),port:Port::new((i/8+1)as u8).unwrap(),channel:(i%8) as u8},
            target:i as u8,rate:0});
        let n=links().requests(Signals(mask<<6),&map,false,&mut requests,&mut bindings).unwrap();
        prop_assert_eq!(n,mask.count_ones()as usize);
        let mut recovered=0;
        for (r,b) in requests[..n].iter().zip(&bindings[..n]){
            prop_assert_eq!(r.port,b.port);
            prop_assert_eq!(r.channels,1<<b.channel);
            prop_assert_eq!(r.device,links().tx);
            recovered|=1<<r.target;
        }
        prop_assert_eq!(recovered,mask);
    }
}

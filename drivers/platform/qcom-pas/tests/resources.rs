//! Provider composition and disjoint physical windows.
use clock::Demand;
use hw::{DmaBuffer, time::ms};
use mdt::{Image, Relocation, Segment, Storage};
use qcom_pas::{
    Buffers, Config, Controller, Error, Invalid, Ports, Signals, Stop,
    power::{Clock, Group, Power as _, Supply, Vote, Votes},
};
use qcom_pas_model::{ClockModel, Firmware, Model, Power, RailModel};
use scm::service::Pas;
use sim::{DMA_BASE, FlatRegs, Sim};
#[test]
fn shared_clocks_and_supplies_retain_strongest_vote() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut supplies = [RailModel::default()];
    let mut clocks = ClockModel::default();
    let groups = [
        Group {
            supplies: &[Supply { index: 0, level: 2 }],
            clocks: &[
                Clock {
                    id: 3,
                    demand: Demand::Rate(123),
                },
                Clock {
                    id: 7,
                    demand: Demand::Gate,
                },
            ],
        },
        Group {
            supplies: &[Supply { index: 0, level: 5 }],
            clocks: &[Clock {
                id: 3,
                demand: Demand::Gate,
            }],
        },
        Group::EMPTY,
    ];
    let mut supply_bus = ();
    let mut clock_bus = ();
    let mut state = Votes::new(groups);
    let mut provider = state
        .port(&mut supplies, &mut supply_bus, &mut clocks, &mut clock_bus)
        .unwrap();
    for (vote, on) in [
        (Vote::Proxy, true),
        (Vote::Active, true),
        (Vote::Proxy, false),
        (Vote::Active, false),
    ] {
        sim.run(provider.vote(&sim, vote, on)).unwrap();
    }
    drop(provider);
    assert_eq!(supplies[0].requests, [2, 5, 5, 0]);
    assert_eq!(
        clocks.requests,
        [
            (3, Demand::Rate(123)),
            (7, Demand::Gate),
            (3, Demand::Rate(123)),
            (7, Demand::Off),
            (3, Demand::Gate),
            (3, Demand::Off)
        ]
    );
}
#[test]
fn duplicate_or_invalid_resources_fail_before_io() {
    let mut rails = [RailModel::default()];
    let mut clocks = ClockModel::default();
    let gate = Clock {
        id: 0,
        demand: Demand::Gate,
    };
    let profiles = [
        Group {
            supplies: &[Supply { index: 1, level: 1 }],
            clocks: &[],
        },
        Group {
            supplies: &[Supply { index: 0, level: 0 }],
            clocks: &[],
        },
        Group {
            supplies: &[],
            clocks: &[gate, gate],
        },
        Group {
            supplies: &[],
            clocks: &[Clock {
                id: 0,
                demand: Demand::Rate(0),
            }],
        },
    ];
    for group in profiles {
        assert!(matches!(
            Votes::new([group, Group::EMPTY, Group::EMPTY]).port(
                &mut rails,
                &mut (),
                &mut clocks,
                &mut ()
            ),
            Err(Error::Invalid(Invalid::Resources))
        ));
    }
    assert_eq!(rails[0].requests.len(), 0);
    assert_eq!(clocks.requests.len(), 0);
}
fn mixed(fixed: u32) -> Vec<u8> {
    let fw = Firmware::new(0, true, b"payload", 10);
    let mut bytes = fw.bytes;
    let mut record = [0u8; 32];
    record[0] = 1;
    record[12..16].copy_from_slice(&fixed.to_le_bytes());
    record[20] = 20;
    bytes.splice(148..148, record);
    bytes[44] = 4;
    bytes[68] = 180;
    bytes[88] = 180;
    bytes[120] = 196;
    bytes
}
#[test]
fn fixed_secondary_memory_is_validated_before_loading() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let image = s.alloc(4096, 4096);
    let mut extra = [s.alloc(4096, 4096)];
    let fixed = extra[0].bus_addr();
    s.with_bus(|bus| bus.region_mut(fixed).fill(0xcc));
    let metadata = s.alloc(4096, 4096);
    let physical = image.bus_addr().0;
    let cfg = Config::firmware(Pas(77));
    let mut c = Controller::new(
        Buffers {
            image,
            metadata,
            assignment: None,
            extra: &mut extra,
        },
        cfg,
    )
    .unwrap();
    for offset in [4090u64, 0] {
        let bytes = mixed(u32::try_from(fixed.0 + offset).unwrap());
        let layout = Image::parse(&bytes)
            .unwrap()
            .layout(Relocation::Individual)
            .unwrap();
        let mut scratch = [Segment::EMPTY; 2];
        let plan = layout
            .place(Storage::Embedded, Some(physical), &mut scratch)
            .unwrap();
        if offset != 0 {
            assert_eq!(c.check(plan), Err(Error::Invalid(Invalid::Segment(3))));
            continue;
        }
        let mut ports = Ports {
            secure: &mut Model::new(&s, cfg.pas, plan),
            power: &mut Power::default(),
            sideband: &mut Signals::default(),
        };
        s.run_within(ms(100), async {
            c.boot(&mut ports, &s, plan).await.unwrap();
            c.shutdown(&mut ports, &s, Stop::Immediate).await.unwrap();
        })
        .unwrap();
    }
    let released = c.into_buffers().ok().unwrap();
    assert_eq!(released.extra[0].read_u8(19), 0);
    assert_eq!(released.extra[0].read_u8(20), 0xcc);
}
#[test]
fn fixed_segment_inside_primary_padding_is_rejected() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let image = s.alloc(4096, 4096);
    let base = image.bus_addr().0;
    let mut scratch = [Segment::EMPTY; 2];
    let bytes = mixed(u32::try_from(base + 100).unwrap());
    let plan = Image::parse(&bytes)
        .unwrap()
        .layout(Relocation::Individual)
        .unwrap()
        .place(Storage::Embedded, Some(base), &mut scratch)
        .unwrap();
    let c = Controller::new(
        Buffers {
            image,
            metadata: s.alloc(4096, 4096),
            assignment: None,
            extra: &mut [],
        },
        Config::firmware(Pas(77)),
    )
    .unwrap();
    assert_eq!(c.check(plan), Err(Error::Invalid(Invalid::Window)));
}

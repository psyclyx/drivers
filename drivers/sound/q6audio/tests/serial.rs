//! AFE serial clock, MI2S data lines and TDM map sequencing.
mod common;
use common::{Memory, sim};
use proptest::prelude::*;
use q6::{Direction, Layout, afe};
use q6audio::{
    DeviceState, Error, Fault, FrontEnd, Invalid,
    serial::{Plan, Tdm},
};
use q6audio_model::Port;
use serial_audio::{Endpoint, Frame, Idle, Link, Sync, Timing};
const PORT: u16 = 0x9002;
fn interface() -> Tdm {
    Tdm {
        frame: Frame::new(Timing::DSP_A, 48_000, 16, 32).unwrap(),
        provider: true,
        drive: true,
        lsb: false,
    }
}
fn fe() -> FrontEnd {
    FrontEnd::new(afe::Port::new(PORT).unwrap())
}
const STEREO: afe::Media = afe::Media {
    rate: 48_000,
    bits: 24,
    channels: 2,
    data: afe::Data::Pcm,
};

#[test]
fn ordered_slots_and_clock_lifetime() {
    for ver in [2, 3] {
        let s = sim();
        s.with_device(|m, _| m.config().afe_api = ver);
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let mut port = Port(&s);
        let mut a = c.bind(&mut port);
        let mut fe = fe();
        let mut interface = interface();
        interface.frame = Frame::new(Timing::DSP_A.polarity(true, true), 48_000, 16, 32).unwrap();
        let plan = interface.plan(24, &[9, 4]).unwrap();
        let clock = plan.clock(5);
        assert_eq!(clock.hz, 24_576_000);
        assert_eq!(clock.attribute, afe::Attribute::Inverted);
        let mut vote = afe::ClockSet {
            layout: a.config().layout,
            clock,
            enable: true,
        };
        s.run(a.command(&s, &vote)).unwrap();
        s.run(fe.serial(&s, &mut a, &plan)).unwrap();
        assert_eq!(fe.state(), DeviceState::Configured);
        s.run(fe.start(&s, &mut a)).unwrap();
        s.with_device(|m, _| {
            let cfg = &m.configured[&PORT];
            assert_eq!(
                &cfg[16..32],
                &[0, 0, 0, 0, 1, 0, 16, 0, 1, 0, 1, 0, 1, 0, 32, 0]
            );
            assert_eq!(&cfg[32..], &0x210u32.to_le_bytes());
            let map = m
                .parameter(apr::service::AFE, PORT, afe::TDM_SLOTS)
                .unwrap();
            assert_eq!(map.len(), if ver >= 3 { 76 } else { 28 });
            assert_eq!(map[0], if ver >= 3 { 2 } else { 1 });
            assert_eq!(&map[4..16], &[2, 0, 24, 0, 0, 0, 0, 0, 36, 0, 16, 0]);
            assert!(map[16..].iter().all(|&v| v == 255));
            assert!(m.running.contains(&PORT));
            assert_eq!(m.clocks.get(&clock.id), Some(&clock.hz));
        });
        assert_eq!(
            s.run(fe.serial(&s, &mut a, &plan)),
            Err(Error::Invalid(Invalid::Busy))
        );
        s.run(fe.stop(&s, &mut a)).unwrap();
        vote.enable = false;
        s.run(a.command(&s, &vote)).unwrap();
        s.with_device(|m, _| assert!(m.clocks.is_empty() && m.running.is_empty()));
        c.stop(&s).unwrap();
    }
}
#[test]
fn version_preflight_and_late_rejection() {
    let s = sim();
    s.with_device(|m, _| m.config().afe_api = 2);
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut a = c.bind(&mut port);
    let mut fe = fe();
    let plan = interface().plan(16, &[0, 1, 2, 3, 4, 5, 6, 7, 8]).unwrap();
    assert_eq!(
        s.run(fe.serial(&s, &mut a, &plan)),
        Err(Error::Invalid(Invalid::Slot))
    );
    s.with_device(|m, _| assert!(m.configured.is_empty()));
    assert_eq!(fe.state(), DeviceState::Idle);

    // A changed peer rejects the map *after* accepting the timing.
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    s.with_device(|m, _| m.config().afe_api = 2);
    let mut port = Port(&s);
    let mut a = c.bind(&mut port);
    assert_eq!(
        s.run(fe.serial(&s, &mut a, &plan)),
        Err(Error::Device(Fault::Status(3)))
    );
    assert_eq!(fe.state(), DeviceState::Idle);
    assert_eq!(
        s.run(fe.start(&s, &mut a)),
        Err(Error::Invalid(Invalid::State))
    );
    s.with_device(|m, _| {
        assert!(m.configured.contains_key(&PORT));
        m.config().afe_api = 3;
    });
    s.run(fe.serial(&s, &mut a, &plan)).unwrap();
    s.run(fe.start(&s, &mut a)).unwrap();
    s.run(fe.stop(&s, &mut a)).unwrap();
}
#[test]
fn stale_and_inconsistent_maps_do_not_start() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut a = c.bind(&mut port);
    let mut fe = fe();
    let plan = interface().plan(24, &[2, 0]).unwrap();
    s.run(fe.serial(&s, &mut a, &plan)).unwrap();
    let cfg = plan.config(fe.port(), a.config().layout).unwrap();
    s.run(fe.configure(&s, &mut a, cfg)).unwrap();
    let map = plan.mapping(3).unwrap().unwrap();
    for offsets in [[0, 4], [0, 9], [0, 64]] {
        let bad = afe::Extra::Slots(afe::SlotMap {
            offsets: &offsets,
            ..map
        });
        assert_eq!(
            s.run(fe.option(&s, &mut a, bad)),
            Err(Error::Device(Fault::Status(2)))
        );
    }
    assert_eq!(
        s.run(fe.start(&s, &mut a)),
        Err(Error::Device(Fault::Status(10)))
    );
    s.run(fe.option(&s, &mut a, afe::Extra::Slots(map)))
        .unwrap();
    s.run(fe.start(&s, &mut a)).unwrap();
    s.run(fe.stop(&s, &mut a)).unwrap();
}
#[test]
fn duplex_alignment_and_high_slot() {
    let interface = Tdm {
        frame: Frame::new(
            Timing {
                sync: Sync::Slot,
                delay: 2,
                ..Timing::DSP_A
            },
            48_000,
            32,
            24,
        )
        .unwrap(),
        lsb: true,
        ..interface()
    };
    let pb = interface.plan(24, &[31, 2]).unwrap();
    let rec = interface.plan(16, &[2, 3]).unwrap();
    let host = pb.duplex(&rec).unwrap();
    assert_eq!((host.tx, host.rx), ((1 << 31) | 4, 12));
    let peer = Endpoint {
        frame: host.frame,
        provider: false,
        tx: 12,
        rx: 4,
        idle: Idle::Release,
    };
    Link::check(host, &[peer], false).unwrap();
    let cfg = pb.config(fe().port(), Layout::Legacy).unwrap();
    let afe::Interface::Tdm(t) = cfg.interface else {
        panic!()
    };
    assert_eq!((t.sync, t.delay, t.width, t.mask), (2, 2, 24, 0x8000_0004));
    let map = pb.mapping(3).unwrap().unwrap();
    assert_eq!(map.offsets, &[93, 6]);
    assert!(map.lsb);
    let changed = Tdm {
        provider: false,
        ..interface
    }
    .plan(16, &[0])
    .unwrap();
    assert!(pb.duplex(&changed).is_err());
    assert!(interface.plan(32, &[0]).is_err());
    assert!(interface.plan(16, &[0, 0]).is_err());
    assert!(interface.plan(16, &[32]).is_err());
}
#[test]
fn multichannel_mi2s_uses_per_line_frequency() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let mut a = c.bind(&mut port);
    let mut fe = FrontEnd::new(afe::Port::new(0x1001).unwrap());
    for (bits, n, lines, mode, hz) in [
        (16, 1, 1, 1, 1_536_000),
        (24, 4, 0x30, 17, 3_072_000),
        (32, 8, 0xf0, 19, 3_072_000),
    ] {
        let media = afe::Media {
            bits,
            channels: n,
            ..STEREO
        };
        let plan = Plan::mi2s(media, lines, false).unwrap();
        assert_eq!(plan.lines(), Some(lines));
        assert_eq!(plan.frame().bclk(), hz);
        assert_eq!(plan.mapping(3), Ok(None));
        assert_eq!(plan.endpoint(Direction::Capture).rx, 3);
        s.run(fe.serial(&s, &mut a, &plan)).unwrap();
        s.with_device(|m, _| {
            let data = &m.configured[&0x1001];
            assert_eq!(&data[6..12], &[mode, 0, u8::from(n > 1), 0, 0, 0]);
        });
        s.run(fe.start(&s, &mut a)).unwrap();
        s.run(fe.stop(&s, &mut a)).unwrap();
    }
    assert!(Plan::mi2s(STEREO, 3, true).is_err());
    assert!(Plan::mi2s(STEREO, 5, true).is_err());
    assert!(
        Plan::mi2s(STEREO, 1, true)
            .unwrap()
            .config(afe::Port::new(PORT).unwrap(), Layout::Legacy)
            .is_err()
    );
}
proptest! {
#[test]
fn slot_map_correspondence(order in prop::collection::vec(0u8..35,0..34),width in prop_oneof![Just(16u8),Just(24),Just(32)]){
let tdm=Tdm{frame:Frame::new(Timing::DSP_B,48_000,32,width).unwrap(),..interface()};
let plan=tdm.plan(16,&order);
let mask=order.iter().fold(0u64,|mask,&i|mask|1<<i);
let valid=!order.is_empty()&&mask.count_ones()as usize==order.len()&&u32::try_from(mask).is_ok();
prop_assert_eq!(plan.is_ok(),valid);
if let Ok(plan)=plan{
let map=plan.mapping(3).unwrap().unwrap();
prop_assert_eq!(map.offsets.len(),order.len());
prop_assert_eq!(plan.endpoint(Direction::Playback).tx,mask);
for (&slot,&offset) in order.iter().zip(map.offsets){
prop_assert_eq!(offset*8,u16::from(width)*u16::from(slot));
}
}
}
}

fn transfer(vanish: Option<usize>) -> (q6audio::Result<()>, usize) {
    let s = sim();
    if let Some(n) = vanish {
        s.with_device(|m, _| m.vanish_at(n));
    }
    let mut mem = Memory::default();
    let mut c = mem.attach(common::config());
    let mut device = fe();
    let result = s
        .run_within(hw::time::ms(100), async {
            let mut port = Port(&s);
            let mut client = c.bind(&mut port);
            client.start(&s).await?;
            let plan = interface().plan(24, &[15, 9])?;
            let mut grant = afe::ClockSet {
                layout: client.config().layout,
                clock: plan.clock(7),
                enable: true,
            };
            client.command(&s, &grant).await?;
            device.serial(&s, &mut client, &plan).await?;
            device.start(&s, &mut client).await?;
            device.stop(&s, &mut client).await?;
            grant.enable = false;
            client.command(&s, &grant).await?;
            c.stop(&s)
        })
        .expect("unbounded TDM transaction");
    if result.is_err() {
        c.after_reset(&s).unwrap();
        device.after_reset(&s, &c).unwrap();
    }
    (result, s.with_device(|m, _| m.accesses))
}
#[test]
fn removal_at_every_clock_and_mapping_transfer() {
    let (r, n) = transfer(None);
    r.unwrap();
    assert!(n >= 16);
    println!("TDM clock, slot map and port {n} accesses");
    for i in 1..=n {
        assert_eq!(transfer(Some(i)), (Err(Error::Gone), i), "access {i}");
    }
}

#[test]
fn regular_lane_masks_remain_distinct_from_service_groups() {
    use q6::Id;
    for layout in [Layout::Legacy, Layout::Instances] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.attach(q6audio::Config {
            layout,
            ..common::config()
        });
        let mut transport = Port(&s);
        let mut a = c.bind(&mut transport);
        s.run(a.start(&s)).unwrap();
        let mut fe = fe();
        let group = fe.port().tdm_group().unwrap();
        let cmd = afe::Group {
            id: group,
            layout,
            config: afe::GroupConfig::Lanes(0x8003),
        };
        s.run(a.command(&s, &cmd)).unwrap();
        s.run(fe.option(&s, &mut a, afe::Extra::TdmLanes(0x100)))
            .unwrap();
        let plan = interface().plan(24, &[2, 5]).unwrap();
        s.run(fe.serial(&s, &mut a, &plan)).unwrap();
        s.run(fe.start(&s, &mut a)).unwrap();
        assert_eq!(
            s.run(fe.option(&s, &mut a, afe::Extra::TdmLanes(3))),
            Err(Error::Invalid(Invalid::Busy))
        );
        s.with_device(|m, _| {
            let get = |port, module| {
                m.parameter(
                    apr::service::AFE,
                    port,
                    Id::new(module, afe::AFE_PARAM_ID_TDM_LANE_CONFIG),
                )
                .unwrap()
            };
            assert_eq!(
                get(PORT, afe::AFE_MODULE_AUDIO_DEV_INTERFACE),
                &[0x02, 0x90, 0, 1]
            );
            assert_eq!(get(0, afe::AFE_MODULE_GROUP_DEVICE), &[0, 0x91, 3, 0x80]);
        });
        s.run(fe.stop(&s, &mut a)).unwrap();
        c.stop(&s).unwrap();
    }
}

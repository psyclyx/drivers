//! Peripheral-owned event and transfer programming.
mod common;
use common::boot;
use hw::{BusAddr, Segment};
use qcom_gsi::{
    Invalid, Offload, Prefetch, QueueState,
    offload::{Link, Peer, Pointers, Wdi2, WifiRx, Xdci},
    regs,
};
use qcom_gsi_model::Model;
use sim::{DMA_BASE, Sim};
const LINK: Link = Link {
    channel: 4,
    event: 6,
    prefetch: Prefetch::Smart,
    threshold: 7,
};
const RX: WifiRx = WifiRx {
    read_index: BusAddr(0x3_0000_1230),
    metadata: 0x4040,
    mux: 2,
};
const WIFI: Wdi2 = Wdi2 {
    transfers: Segment::new(BusAddr(0x2_0000_0800), 128),
    events: Segment::new(BusAddr(0x4_0000_1000), 64),
    write_index: BusAddr(0x4_0000_3000),
    rx: Some(RX),
    moderation: 8,
};
#[test]
fn wifi_uplink_and_downlink_ring_geometry_and_prime() {
    for rx in [None, Some(RX)] {
        let s = Sim::new(Model::default(), DMA_BASE);
        let mut c = boot(&s);
        let mut link = Offload::new(LINK, Peer::Wifi(Wdi2 { rx, ..WIFI })).unwrap();
        s.run(link.setup(&mut c, &s)).unwrap();
        let (tx, ev) = if rx.is_some() { (16, 8) } else { (8, 16) };
        s.with_device(|m, _| {
            assert_eq!(m.get(regs::CH_C_CNTXT_0.at(4, 128)) >> 24, tx);
            assert_eq!(m.get(regs::EV_CH_E_CNTXT_0.at(6, 128)) >> 24, ev);
            assert_eq!(m.get(regs::EV_CH_DOORBELL_0.at(6, 8)), 0x1040 + ev);
            assert_eq!(m.get(regs::EV_CH_DOORBELL_1.at(6, 8)), 4);
            assert_eq!(m.get(regs::CH_C_QOS.at(4, 128)), 0x0007_0a01);
            assert_eq!(m.get(regs::EV_CH_E_SCRATCH_0.at(6, 128)), 8);
            assert_eq!(
                m.get(regs::CH_C_SCRATCH_2.at(4, 128)),
                if rx.is_some() { 0x4040_0048 } else { 4 }
            );
        });
        s.run(link.start(&mut c, &s)).unwrap();
        if rx.is_some() {
            link.set_mux(&mut c, 0x3333, 0x88).unwrap();
            s.with_device(|m, _| assert_eq!(m.get(regs::CH_C_SCRATCH_2.at(4, 128)), 0x3333_1108));
        } else {
            assert_eq!(
                link.set_mux(&mut c, 0x3333, 0x88),
                Err(Invalid::Protocol.into())
            );
        }
        s.run(link.stop(&mut c, &s, true)).unwrap();
        s.run(link.reset(&mut c, &s)).unwrap();
        assert_eq!(link.state(), QueueState::Ready);
        s.run(link.release(&mut c, &s)).unwrap();
        c.shutdown(&s).unwrap();
    }
}
#[test]
fn held_channel_requires_flow_state_and_matching_selector() {
    use qcom_gsi::{
        Remote,
        RemoteOp::{DisableFlow, EnableFlow},
        RemoteReply,
    };
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut c = boot(&s);
    let id = LINK.channel;
    let enable = Remote::new(0, id, EnableFlow);
    let disable = Remote::new(0, id, DisableFlow);
    assert_eq!(c.flow_controlled(id), Err(Invalid::Index.into()));
    assert_eq!(c.flow_controlled(32), Err(Invalid::Index.into()));
    let mut link = Offload::new(LINK, Peer::Wifi(WIFI)).unwrap();
    s.run(link.setup(&mut c, &s)).unwrap();
    assert_eq!(s.run(c.remote(&s, enable)), Ok(RemoteReply::NotRunning));
    s.run(link.start(&mut c, &s)).unwrap();
    for (request, held) in [
        (Remote::new(1, id, EnableFlow), false),
        (enable, true),
        (
            Remote {
                secondary: true,
                ..enable
            },
            true,
        ),
        (disable, true),
        (
            Remote {
                secondary: true,
                ..disable
            },
            false,
        ),
        (enable, true),
    ] {
        assert_eq!(s.run(c.remote(&s, request)), Ok(RemoteReply::Done));
        assert_eq!(c.flow_controlled(id), Ok(held));
    }
    s.run(link.stop(&mut c, &s, false)).unwrap();
    assert_eq!(c.flow_controlled(id), Ok(false));
    s.run(link.release(&mut c, &s)).unwrap();
    assert_eq!(c.flow_controlled(id), Err(Invalid::Index.into()));
    c.shutdown(&s).unwrap();
    assert_eq!(c.flow_controlled(id), Err(Invalid::State.into()));
}

#[test]
fn peers_reject_invalid_ranges_and_detect_link_trb_rollover() {
    let mut wifi = WIFI;
    wifi.events = wifi.transfers;
    assert_eq!(wifi.scratch(), None);
    wifi.events = Segment::new(BusAddr(u64::MAX - 63), 64);
    assert_eq!(wifi.scratch(), None);
    let mut usb = Xdci {
        trbs: Segment::new(BusAddr(0x400), 96),
        producer: false,
        command: BusAddr(0x8_0044),
        count: BusAddr(0x9_0060),
        kilobytes: 4,
        resource: 2,
    };
    let mut p = Pointers {
        read: BusAddr(0x440),
        write: BusAddr(0x450),
        event_read: BusAddr(0x400),
        event_write: BusAddr(0x420),
    };
    assert!(usb.empty(p));
    p.event_read = BusAddr(0x410);
    assert!(!usb.empty(p));
    usb.producer = true;
    p.read = p.write;
    assert!(usb.empty(p));
    usb.resource = 128;
    assert_eq!(usb.scratch(), None);
    usb.resource = 1;
    usb.count = BusAddr(1 << 40);
    assert_eq!(usb.scratch(), None);
    usb.count = BusAddr(0);
    usb.trbs.addr = BusAddr(0x440);
    assert_eq!(usb.scratch(), None);
    assert!(
        Offload::new(
            Link {
                channel: 33,
                ..LINK
            },
            Peer::Wifi(WIFI)
        )
        .is_err()
    );
    assert!(
        Offload::new(LINK, Peer::Wifi(WIFI))
            .unwrap()
            .doorbells(BusAddr(u64::MAX - 3))
            .is_err()
    );
}

#[test]
fn wifi_rejects_index_aliases_and_unrepresentable_limits() {
    for address in [
        WIFI.transfers.addr,
        WIFI.events.addr,
        BusAddr(u64::MAX - 3),
        BusAddr(3),
    ] {
        assert_eq!(
            Wdi2 {
                write_index: address,
                ..WIFI
            }
            .scratch(),
            None
        );
        assert_eq!(
            Wdi2 {
                rx: Some(WifiRx {
                    read_index: address,
                    ..RX
                }),
                ..WIFI
            }
            .scratch(),
            None
        );
    }
    assert_eq!(
        Wdi2 {
            rx: Some(WifiRx {
                read_index: WIFI.write_index,
                ..RX
            }),
            ..WIFI
        }
        .scratch(),
        None
    );
}

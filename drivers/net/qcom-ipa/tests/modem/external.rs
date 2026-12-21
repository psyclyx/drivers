//! External Wi-Fi rings and USB transport through the same IPA binding.
use super::{begin, pending, stop};
use hw::{BusAddr, Mmio, Segment};
use qcom_gsi::{
    Prefetch, QueueState, Remote, RemoteOp, Slot,
    offload::{Link, Peer, Wdi2, WifiRx, Xdci},
    regs::{CH_C_SCRATCH_2, GENERIC_CMD},
};
use qcom_ipa::{
    Buffer, Endpoint, Error, Fault, Invalid, Pipe, Wait,
    external::{Clearance, Client, External, WDI_AGGREGATION},
    modem::Event,
    regs::{ENDP_INIT_CTRL, ENDP_INIT_HOL_BLOCK_EN, STRIDE},
};
use qcom_ipa_model::{
    fixture::{self as f, DOWN, UP},
    modem::PEER,
};
use qmi::ipa::{self as wire, control::Clear};
fn ignore(_: Event<'_>) {}
pub(super) fn link(p: Pipe) -> Link {
    Link {
        channel: p.channel,
        event: p.channel,
        prefetch: Prefetch::Smart,
        threshold: 6,
    }
}
pub(super) fn wifi(tx: bool) -> Peer {
    let base = 0x3_0000_0000 + 0x4000 * u64::from(!tx);
    Peer::Wifi(Wdi2 {
        transfers: Segment::new(BusAddr(base), 256),
        events: Segment::new(BusAddr(base + 0x1000), 256),
        write_index: BusAddr(base + 0x2000),
        moderation: 8,
        rx: tx.then_some(WifiRx {
            read_index: BusAddr(base + 0x2004),
            metadata: 0xffff,
            mux: 35,
        }),
    })
}
#[test]
fn bind_wdi2_metadata_and_suspend_across_all_three_cancellation_boundaries() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut ext = External::new(&c, UP, link(pipes[2]), wifi(true)).unwrap();
    let db = ext.doorbells(BusAddr(0x5_0000_0000)).unwrap();
    assert_ne!(db.transfer, db.event);
    assert!(db.transfer.0 > u64::from(u32::MAX));
    assert!(External::new(&c, UP, link(pipes[2]), wifi(false)).is_err());
    assert!(External::new(&c, UP, link(pipes[3]), wifi(true)).is_err());
    assert!(External::new(&c, f::CMD, link(pipes[0]), wifi(true)).is_err());
    let delay = ENDP_INIT_CTRL.at(UP as usize, STRIDE);
    let scratch = CH_C_SCRATCH_2.at(pipes[2].channel as usize, 128);
    s.run(ext.connect(&s, &c, &mut g)).unwrap();
    assert_eq!(s.mmio().read(delay), 2);
    let metadata = c.metadata_offset(UP).unwrap() / 4;
    let word = |mux: u32| u32::from(metadata) << 16 | mux << 5 | 8;
    assert_eq!(s.with_device(|m, _| m.gsi.get(scratch)), word(35u32));
    ext.mux(&mut g, 128).unwrap();
    assert_eq!(s.with_device(|m, _| m.gsi.get(scratch)), word(128u32));
    s.run(ext.start(&s, &c, &mut g)).unwrap();
    assert_eq!(s.mmio().read(delay), 0);
    assert_eq!(s.run(ext.release(&s, &mut g)), Err(Invalid::Busy.into()));
    let (mut service, mut peer, _) = begin(&s);
    let mut client = Client {
        port: &mut peer,
        link: &mut service,
        event: ignore,
    };
    client.port.stalled = true;
    pending(ext.suspend(&s, &c, &mut g, &mut client));
    assert_eq!(ext.clearance(), Clearance::Enabling);
    let request = ext.pending().unwrap();
    assert_eq!(request.id, wire::CLEAR);
    assert_eq!(
        client.port.clear,
        Some(Clear::Enable {
            id: u32::from(UP),
            sources: 1 << UP,
            throttle: None
        })
    );
    assert!(matches!(
        s.run(ext.suspend(&s, &c, &mut g, &mut client)),
        Err(Error::Timeout {
            waiting_for: Wait::Modem,
            ..
        })
    ));
    assert_eq!(ext.pending(), Some(request));
    assert_eq!(s.run(ext.stop(&s, &c, &mut g)), Err(Invalid::Busy.into()));
    assert_eq!(client.port.requests.len(), 2);
    client.port.stalled = false;
    s.with_device(|m, _| m.gsi.stalled = true);
    pending(ext.suspend(&s, &c, &mut g, &mut client));
    assert_eq!(ext.clearance(), Clearance::Held);
    assert_eq!(ext.state(), QueueState::Pausing);
    assert!(ext.pending().is_none());
    client.port.stalled = true;
    s.with_device(|m, _| m.gsi.stalled = false);
    assert!(matches!(
        s.run(ext.suspend(&s, &c, &mut g, &mut client)),
        Err(Error::Timeout {
            waiting_for: Wait::Modem,
            ..
        })
    ));
    assert_eq!(ext.clearance(), Clearance::Releasing);
    assert_eq!(ext.state(), QueueState::Paused);
    assert_eq!(ext.pending().unwrap().id, wire::RELEASE);
    assert_eq!(client.port.clear, None);
    assert_eq!(ext.mux(&mut g, 8), Err(Invalid::Busy.into()));
    client.port.stalled = false;
    s.run(ext.suspend(&s, &c, &mut g, &mut client)).unwrap();
    assert_eq!(client.port.requests.len(), 3);
    assert_eq!(ext.clearance(), Clearance::Idle);
    assert_eq!(s.mmio().read(delay), 2);
    s.run(ext.reset(&s, &mut g)).unwrap();
    assert_eq!(s.with_device(|m, _| m.gsi.get(scratch)), word(128u32));
    s.run(ext.release(&s, &mut g)).unwrap();
    assert_eq!(ext.state(), QueueState::Released);
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
#[test]
fn modem_loss_drops_secondary_flow_control_then_stops_locally() {
    for held in [false, true] {
        let pipes = f::pipes();
        let s = f::system(&pipes);
        let (mut c, mut g) = f::boot(&s, &pipes);
        let mut slots = [Slot::new(); 16];
        let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
        let mut slots = [Slot::new(); 8];
        let mut pool = [Buffer::new(s.alloc(512, 64))];
        let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
        let mut ext = External::new(&c, UP, link(pipes[2]), wifi(true)).unwrap();
        s.run(ext.connect(&s, &c, &mut g)).unwrap();
        s.run(ext.start(&s, &c, &mut g)).unwrap();
        let (mut service, mut peer, _) = begin(&s);
        let mut client = Client {
            port: &mut peer,
            link: &mut service,
            event: ignore,
        };
        client.port.reject = Some(10);
        assert_eq!(
            s.run(ext.suspend(&s, &c, &mut g, &mut client)),
            Err(Fault::Modem(10).into())
        );
        assert_eq!(ext.clearance(), Clearance::Idle);
        assert_eq!(ext.state(), QueueState::Running);
        if held {
            s.with_device(|m, _| m.gsi.stalled = true);
            pending(ext.suspend(&s, &c, &mut g, &mut client));
            assert_eq!(ext.clearance(), Clearance::Held);
            s.with_device(|m, _| m.gsi.stalled = false);
            client.link.disconnect(&s);
        } else {
            client.port.gone_at = Some(client.port.accesses + 2);
            assert_eq!(
                s.run(ext.suspend(&s, &c, &mut g, &mut client)),
                Err(Error::Gone)
            );
            assert_eq!(ext.clearance(), Clearance::Enabling);
        }
        let count = client.port.accesses;
        assert_eq!(
            s.run(ext.suspend(&s, &c, &mut g, &mut client)),
            Err(Error::Gone)
        );
        client.link.reset(&s, PEER.node, true).unwrap();
        assert_eq!(
            s.run(ext.suspend(&s, &c, &mut g, &mut client)),
            Err(Error::Gone)
        );
        assert_eq!(client.port.accesses, count);
        s.run(ext.offline(&s, &c, &mut g)).unwrap();
        let req = Remote {
            secondary: true,
            ..Remote::new(0, pipes[2].channel, RemoteOp::DisableFlow)
        };
        if !held {
            assert!(s.with_device(|m, _| {
                m.gsi
                    .commands
                    .contains(&(GENERIC_CMD, req.encode().unwrap()))
            }));
        }
        assert_eq!(ext.clearance(), Clearance::Idle);
        assert_eq!(ext.state(), QueueState::Paused);
        s.run(ext.release(&s, &mut g)).unwrap();
        stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
    }
}
#[test]
fn wdi_consumer_close_on_pause_and_hard_aggregation_limit() {
    let mut pipes = f::pipes();
    pipes[3] = Pipe::ap(DOWN, 7, Endpoint::downlink(0, false, Some(WDI_AGGREGATION)));
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    assert_eq!(WDI_AGGREGATION.capacity(), Some(2048));
    let mut ext = External::new(&c, DOWN, link(pipes[3]), wifi(false)).unwrap();
    let holb = ENDP_INIT_HOL_BLOCK_EN.at(DOWN as usize, STRIDE);
    s.run(ext.connect(&s, &c, &mut g)).unwrap();
    assert_eq!(s.mmio().read(holb), 1);
    assert_eq!(ext.mux(&mut g, 1), Err(Invalid::Direction.into()));
    s.run(ext.start(&s, &c, &mut g)).unwrap();
    assert_eq!(s.mmio().read(holb), 0);
    s.with_device(|m, _| {
        m.set(qcom_ipa::regs::STATE_AGGR_ACTIVE, 1 << DOWN);
        m.stall_close = true;
    });
    assert!(matches!(
        s.run(ext.stop(&s, &c, &mut g)),
        Err(Error::Timeout {
            waiting_for: Wait::Aggregate,
            ..
        })
    ));
    assert_eq!(ext.state(), QueueState::Running);
    assert_eq!(s.mmio().read(holb), 1);
    s.with_device(|m, _| m.stall_close = false);
    s.run(ext.stop(&s, &c, &mut g)).unwrap();
    assert_eq!(c.active(), Ok(0));
    s.run(ext.release(&s, &mut g)).unwrap();
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
#[test]
fn xdci_transfer_resource_and_peer_doorbell_pair() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let usb = Xdci {
        producer: true,
        trbs: Segment::new(BusAddr(0x2_0000_4000), 256),
        command: BusAddr(0x1_0000_3210),
        count: BusAddr(0x1_0000_1240),
        kilobytes: 8,
        resource: 0,
    };
    let mut ext = External::new(&c, UP, link(pipes[2]), Peer::Usb(usb)).unwrap();
    s.run(ext.connect(&s, &c, &mut g)).unwrap();
    ext.resource(&mut g, 15).unwrap();
    assert_eq!(
        ext.peer(),
        Peer::Usb(Xdci {
            resource: 15,
            ..usb
        })
    );
    assert_eq!(ext.mux(&mut g, 22), Err(Invalid::Channel.into()));
    s.run(ext.start(&s, &c, &mut g)).unwrap();
    s.run(ext.stop(&s, &c, &mut g)).unwrap();
    s.run(ext.release(&s, &mut g)).unwrap();
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

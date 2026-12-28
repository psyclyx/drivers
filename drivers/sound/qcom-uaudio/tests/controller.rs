//! Multi-stream ownership, recovery, peer loss and cleanup ordering.
mod common;
use common::{CAP, Memory, World, config, stop};
use hw::{NopHal, time::us};
use qcom_uaudio::{
    Bus, Controller, Error, Fault, Invalid, Outcome, Reject, Slot, State, Wait, wire,
};
use qcom_uaudio_model::{Action, Fault as Inject, PAGE, PEER, PLAY};
use qmi::{Header, Kind};
use qrtr::Address;

#[test]
fn stream_lease_and_descriptors() {
    let mut slots = [Slot::EMPTY];
    let mut m = Memory::default();
    let mut c = m.controller(&mut slots);
    let mut w = World::new();
    w.host.feedback = true;
    assert_eq!(w.step(&mut c), Err(Error::Invalid(Invalid::State)));
    c.start(&w.sim).unwrap();
    assert_eq!(w.step(&mut c), Ok(None));
    assert_eq!(w.issue(&mut c, PLAY, 0x201), Outcome::Enabled(PLAY.token));
    assert_eq!(c.leases(), 1);
    let r = w.port.reply(0);
    assert_eq!(r.header, Header::request(0x201, 1).response());
    assert!(r.status().unwrap().is_ok());
    assert_eq!(r.u32(0x10), Ok(0));
    assert_eq!(r.u32(0x12), Ok(3));
    assert_eq!(r.u32(0x13), Ok(0x2_0000));
    assert_eq!(r.array(0x14), Ok([9, 4, 1, 1, 2, 1, 2, 0, 0]));
    assert_eq!(r.array(0x15), Ok([9, 5, 2, 5, 0xc0, 0, 1, 0, 0x83]));
    assert_eq!(r.array(0x16), Ok([7, 5, 0x83, 17, 4, 0, 1, 0, 0]));
    assert_eq!(r.u16(0x17), Ok(0x100));
    assert_eq!(r.u8(0x18), Ok(3));
    assert_eq!(r.u8(0x19), Ok(2));
    assert_eq!(r.u8(0x1b), Ok(1));
    assert_eq!(r.u32(0x1c), Ok(3));
    assert_eq!(r.u8(0x1d), Ok(2));
    assert_eq!(w.port.received[0].len(), wire::RESPONSE);
    let pages = r.bytes(0x1a).unwrap();
    assert_eq!(&pages[..8], &0x7_0001_0000u64.to_le_bytes());
    assert_eq!(&pages[8..16], &0x2000_0000u64.to_le_bytes());
    assert_eq!(&pages[76..80], &(2 * PAGE).to_le_bytes());
    assert_eq!(&pages[80..], &[0; 20]);
    assert_eq!(
        w.issue(&mut c, stop(PLAY), 0x202),
        Outcome::Disabled(PLAY.token)
    );
    assert_eq!(c.leases(), 0);
    w.shutdown(&mut c);
    assert_eq!(
        w.host.log,
        [
            Action::Prepare(PLAY.token, true),
            Action::Stop(PLAY.token, true),
            Action::Release(PLAY.token, true)
        ]
    );
    assert_eq!(m.domain.maps.len(), 0);
    assert_eq!(m.domain.done.len(), 8);
    assert_eq!(m.domain.done, m.flush.log);
}
#[test]
fn duplex_shares_event_until_final_release() {
    let mut slots = [Slot::EMPTY, Slot::EMPTY];
    let mut m = Memory::default();
    let mut c = m.controller(&mut slots);
    let mut w = World::new();
    c.start(&w.sim).unwrap();
    assert_eq!(w.issue(&mut c, PLAY, 1), Outcome::Enabled(PLAY.token));
    assert_eq!(w.issue(&mut c, CAP, 2), Outcome::Enabled(CAP.token));
    assert_eq!(w.issue(&mut c, CAP, 3), Outcome::Rejected(Reject::Busy));
    assert_eq!(c.leases(), 2);
    let out = w.port.reply(0).bytes(0x1a).unwrap();
    let input = w.port.reply(1).bytes(0x1a).unwrap();
    assert_eq!(out[..20], input[..20]);
    assert_ne!(out[20..28], input[20..28]);
    assert_eq!(&out[40..60], &[0; 20]);
    assert_eq!(
        w.issue(&mut c, stop(PLAY), 4),
        Outcome::Disabled(PLAY.token)
    );
    assert_eq!(w.issue(&mut c, stop(CAP), 5), Outcome::Disabled(CAP.token));
    assert_eq!(
        w.issue(&mut c, stop(CAP), 6),
        Outcome::Rejected(Reject::NotFound)
    );
    assert_eq!(
        w.host.log,
        [
            Action::Prepare(PLAY.token, true),
            Action::Prepare(CAP.token, false),
            Action::Stop(PLAY.token, false),
            Action::Release(PLAY.token, false),
            Action::Stop(CAP.token, true),
            Action::Release(CAP.token, true)
        ]
    );
    assert_eq!(m.domain.done.len(), 10);
    assert_eq!(m.domain.maps.len(), 0);
}
#[test]
fn prepare_errors_and_invalid_resources_are_unwound() {
    let mut slots = [Slot::EMPTY, Slot::EMPTY];
    let mut m = Memory::default();
    let mut c = m.controller(&mut slots);
    let mut w = World::new();
    c.start(&w.sim).unwrap();
    w.host.fault = Some(Inject::Prepare);
    assert_eq!(w.issue(&mut c, PLAY, 1), Outcome::Rejected(Reject::Io));
    w.host.fault = Some(Inject::BadPage);
    assert_eq!(w.issue(&mut c, PLAY, 2), Outcome::Rejected(Reject::Invalid));
    assert_eq!(w.port.reply(1).i32(0x11), Ok(-22));
    assert_eq!(c.leases(), 0);
    assert_eq!(w.issue(&mut c, PLAY, 3), Outcome::Enabled(PLAY.token));
    w.host.fault = Some(Inject::BadEvent);
    assert_eq!(w.issue(&mut c, CAP, 4), Outcome::Rejected(Reject::Busy));
    assert_eq!(c.leases(), 1);
    w.shutdown(&mut c);
    assert_eq!(m.domain.done.len(), 6);
    assert_eq!(m.domain.maps.len(), 0);
}
#[test]
fn partial_mapping_failure_rolls_back() {
    for n in 0..4 {
        let mut slots = [Slot::EMPTY];
        let mut m = Memory::default();
        m.domain.fail = Some(n);
        let mut c = m.controller(&mut slots);
        let mut w = World::new();
        c.start(&w.sim).unwrap();
        w.host.feedback = true;
        assert_eq!(w.issue(&mut c, PLAY, 1), Outcome::Rejected(Reject::Memory));
        assert_eq!(c.leases(), 0);
        assert_eq!(w.port.reply(0).get(0x1a), Ok(None));
        assert_eq!(m.domain.maps.len(), 0);
        assert_eq!(m.domain.done.len(), 2 * n);
    }
}
#[test]
fn invalidation_or_unmap_failure_retains_backing() {
    for invalidation in [false, true] {
        let mut slots = [Slot::EMPTY];
        let mut m = Memory::default();
        m.domain.reject_unmap = !invalidation;
        m.flush.fail = invalidation;
        let mut c = m.controller(&mut slots);
        let mut w = World::new();
        c.start(&w.sim).unwrap();
        if !invalidation {
            w.issue(&mut c, PLAY, 1);
        }
        w.port.post(if invalidation { PLAY } else { stop(PLAY) }, 2);
        let err = if invalidation {
            Fault::Invalidate(hw::Kind::Device)
        } else {
            Fault::Unmap(hw::Kind::Device)
        };
        assert_eq!(w.step(&mut c), Err(Error::Device(err)));
        assert_eq!(c.leases(), 1);
        assert_eq!(c.state(), State::Failed);
        assert!(!w.host.log.iter().any(|a| matches!(a, Action::Release(..))));
        w.shutdown(&mut c);
        assert_eq!(c.leases(), 0);
        assert_eq!(m.domain.maps.len(), 0);
        assert_eq!(m.flush.log, m.domain.done);
    }
}
#[test]
fn cancelled_platform_or_iotlb_operation_keeps_lease() {
    for flush in [false, true] {
        let mut m = Memory::default();
        let mut slots = [Slot::EMPTY];
        let mut w = World::new();
        if flush {
            m.flush.delay = us(100);
        } else {
            w.host.delay = us(100);
        }
        let mut c = m.controller(&mut slots);
        c.start(&w.sim).unwrap();
        w.port.post(PLAY, 1);
        let mut scratch = [0; wire::REQUEST];
        let future = c.service(&mut w.host, &mut w.port, &w.sim, &mut scratch);
        assert!(w.sim.run_within(us(1), future).is_none());
        assert_eq!(c.state(), State::Changing);
        assert_eq!(c.leases(), 1);
        w.shutdown(&mut c);
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(m.domain.maps.len(), 0);
    }
}
#[test]
fn host_release_errors_are_retryable() {
    for failure in [Inject::Stop, Inject::Release] {
        let mut m = Memory::default();
        let mut slots = [Slot::EMPTY];
        let mut c = m.controller(&mut slots);
        let mut w = World::new();
        c.start(&w.sim).unwrap();
        w.issue(&mut c, PLAY, 1);
        w.host.fault = Some(failure);
        w.port.post(stop(PLAY), 2);
        assert_eq!(
            w.step(&mut c),
            Err(Error::Device(Fault::Host(hw::Kind::Device)))
        );
        assert_eq!(c.leases(), 1);
        w.shutdown(&mut c);
        assert_eq!(m.domain.maps.len(), 0);
        assert_eq!(m.domain.done.len(), 6);
    }
}
#[test]
fn reply_backpressure_and_duplicate_transactions() {
    let mut m = Memory::default();
    let mut slots = [Slot::EMPTY];
    let mut c = m.controller(&mut slots);
    let mut w = World::new();
    c.start(&w.sim).unwrap();
    w.port.busy = 50;
    w.port.post(PLAY, 44);
    assert!(matches!(
        w.step(&mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert!(c.pending());
    w.port.busy = 0;
    assert_eq!(w.step(&mut c), Ok(Some(Outcome::Enabled(PLAY.token))));
    assert_eq!(w.issue(&mut c, PLAY, 44), Outcome::Replayed);
    assert_eq!(w.host.log.len(), 1);
    assert_eq!(w.port.received[0], w.port.received[1]);
    let req = stop(PLAY);
    w.issue(&mut c, req, 45);
    assert_eq!(w.issue(&mut c, req, 45), Outcome::Replayed);
    assert_eq!(w.host.log.len(), 3);
}
#[test]
fn invalid_peer_and_bad_requests_do_not_acquire() {
    let mut m = Memory::default();
    let mut slots = [Slot::EMPTY];
    let mut c = m.controller(&mut slots);
    let mut w = World::new();
    c.start(&w.sim).unwrap();
    w.port.raw(Address::new(10, 20), &[0; 7]);
    assert_eq!(w.step(&mut c), Err(Error::Invalid(Invalid::Peer)));
    w.port.raw(PEER, &[0, 2, 0, 1, 0, 5, 0]);
    assert_eq!(
        w.step(&mut c),
        Ok(Some(Outcome::Protocol(qmi::code::MALFORMED_MSG)))
    );
    assert!(!w.port.reply(0).status().unwrap().is_ok());
    w.port.raw(PEER, &[0, 3, 0, 1, 0, 0, 0]);
    assert_eq!(w.step(&mut c), Ok(Some(Outcome::Rejected(Reject::Invalid))));
    w.port.raw(PEER, &[0, 3, 0, 2, 0, 0, 0]);
    assert_eq!(
        w.step(&mut c),
        Ok(Some(Outcome::Protocol(qmi::code::INVALID_ID)))
    );
    assert_eq!(w.host.log.len(), 0);
    w.port.vanish();
    assert_eq!(w.step(&mut c), Err(Error::Gone));
}
#[test]
fn disconnect_waits_for_all_release_requests() {
    let mut m = Memory::default();
    let mut slots = [Slot::EMPTY, Slot::EMPTY];
    let mut c = m.controller(&mut slots);
    let mut w = World::new();
    c.start(&w.sim).unwrap();
    w.issue(&mut c, PLAY, 1);
    w.issue(&mut c, CAP, 2);
    w.port.post(stop(PLAY), 3);
    w.port.post(PLAY, 4);
    w.port.post(stop(CAP), 5);
    w.disconnect(&mut c).unwrap();
    assert_eq!(c.leases(), 0);
    assert_eq!(w.port.reply(2).header.kind, Kind::Indication);
    assert_eq!(w.port.reply(2).u32(1), Ok(1));
    assert_eq!(w.port.reply(2).u32(2), Ok(3));
    assert_eq!(w.port.reply(4).u32(0x10), Ok(1));
    assert_eq!(m.domain.maps.len(), 0);
}
#[test]
fn disconnect_timeout_retains_live_maps() {
    let mut m = Memory::default();
    let mut slots = [Slot::EMPTY];
    let mut c = m.controller(&mut slots);
    let mut w = World::new();
    c.start(&w.sim).unwrap();
    w.issue(&mut c, PLAY, 1);
    assert!(matches!(
        w.disconnect(&mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Release,
            ..
        })
    ));
    assert_eq!(c.leases(), 1);
    w.shutdown(&mut c);
    assert_eq!(m.domain.maps.len(), 0);
}
#[test]
fn invalid_initial_configuration() {
    let mut m = Memory::default();
    let mut slots = [Slot::EMPTY];
    let mut cfg = config();
    cfg.window.base = 3;
    assert!(
        Controller::new(
            &mut slots,
            Bus {
                domain: &mut m.domain,
                invalidator: &mut m.flush
            },
            cfg
        )
        .is_err()
    );
}
#[test]
fn futures() {
    let mut m = Memory::default();
    let mut slots = [Slot::EMPTY];
    let mut c = m.controller(&mut slots);
    let mut w = World::new();
    let hal = NopHal;
    let mut scratch = [0; wire::REQUEST];
    {
        let f = c.service(&mut w.host, &mut w.port, &hal, &mut scratch);
        hw::testing::assert_send(&f);
        println!("service {}", size_of_val(&f));
    }
    {
        let f = c.disconnect(&mut w.host, &mut w.port, &hal, &mut scratch, 2);
        hw::testing::assert_send(&f);
        println!("disconnect {}", size_of_val(&f));
    }
    {
        let f = c.shutdown(&mut w.host, &hal);
        hw::testing::assert_send(&f);
        println!("shutdown {}", size_of_val(&f));
    }
}

#[test]
fn pending_reply_is_never_sent_to_a_replacement_peer() {
    let mut slots = [Slot::EMPTY];
    let mut mem = Memory::default();
    let mut c = mem.controller(&mut slots);
    let mut w = World::new();
    assert_eq!(
        c.rebind(Address::control(5)),
        Err(Error::Invalid(Invalid::Peer))
    );
    c.start(&w.sim).unwrap();
    w.port.busy = 50;
    w.port.post(PLAY, 1);
    assert!(matches!(
        w.step(&mut c),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    assert!(c.pending());
    let mut p = ipc_model::Boot::new(&mut w.port, 7);
    p.port.busy = 0;
    assert_eq!(
        w.sim
            .run(c.service(&mut w.host, &mut p, &w.sim, &mut [0; wire::REQUEST])),
        Err(Error::Gone)
    );
    assert!(c.pending());
    assert_eq!(c.leases(), 1);
    assert_eq!(p.port.received.len(), 0);
    assert_eq!(c.state(), State::Failed);
    c.lost(&w.sim);
    w.shutdown(&mut c);
    assert!(!c.pending());
    c.rebind(PEER).unwrap();
    c.start(&w.sim).unwrap();
    assert_eq!(w.issue(&mut c, PLAY, 1), Outcome::Enabled(PLAY.token));
    w.shutdown(&mut c);
}
/// The OnePlus 15 gives the service stream 11 and interrupter 2. Its USB
/// core reports a freed transfer ring, which ends the stream like a
/// disconnect.
#[test]
fn canoe_stream_and_ring_loss() {
    let mut m = Memory::default();
    let mut slots = [Slot::EMPTY];
    let mut cfg = config();
    cfg.interrupter = 2;
    cfg.window.sid = 0x0b;
    cfg.window.base = 0x1000;
    let mut c = Controller::new(
        &mut slots,
        Bus {
            domain: &mut m.domain,
            invalidator: &mut m.flush,
        },
        cfg,
    )
    .unwrap();
    let mut w = World::new();
    c.start(&w.sim).unwrap();
    assert_eq!(w.issue(&mut c, PLAY, 1), Outcome::Enabled(PLAY.token));
    let reply = w.port.reply(0);
    assert_eq!(reply.u8(0x1b), Ok(2));
    let pages = reply.bytes(0x1a).unwrap();
    assert_eq!(&pages[..8], &0xb_0000_1000u64.to_le_bytes());
    w.port.post(stop(PLAY), 2);
    w.disconnect(&mut c).unwrap();
    assert_eq!(c.leases(), 0);
    // The same device can stream again.
    assert_eq!(w.issue(&mut c, PLAY, 3), Outcome::Enabled(PLAY.token));
    w.shutdown(&mut c);
    assert_eq!(m.domain.maps.len(), 0);
}

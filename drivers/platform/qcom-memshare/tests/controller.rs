//! Allocation policy, VM transitions, sender binding and recovery.
mod common;
use common::{ALLOC, CONFIG, KEY, PEER, PROFILE, QUERY, fixture, free, world};
use hw::{BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, time::us};
use ipc_model::Socket;
use proptest::prelude::*;
use qcom_memshare::{
    Client, Controller, Error, Event, Fault, Fixed, Invalid, Key, Outcome, Owner, Policy,
    Processor, Profile, Reservation, State, Wait,
};
use qcom_memshare_model::{Fault as Remote, packet};
use qmi::memshare::{self as wire, Block, Blocks, Release, Request};
use qmi::{Header, Message, Status, code};
#[test]
fn dynamic_heap_vms_padding_and_guard() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    assert_eq!(r.service(), Ok(None));
    assert_eq!(r.request(PEER, QUERY), Outcome::Capacity(0, 6000));
    let Outcome::Allocated(0, 7, b) = r.request(PEER, ALLOC) else {
        unreachable!()
    };
    assert_eq!(b.bytes, 5001);
    assert_eq!(r.monitor.active[&b.address].0, PROFILE.vmid);
    assert_eq!(r.monitor.active[&b.address].1.size, 8192);
    assert_eq!(r.heap.allocated[0].2, 12288);
    r.s.with_bus(|bus| {
        let bytes = bus.region_mut(BusAddr(b.address));
        assert!(bytes[..8192].iter().all(|v| *v == 0));
        assert!(bytes[8192..].iter().all(|v| *v == 0xa5));
        bytes[..8192].fill(0x39);
    });
    assert_eq!(r.request(PEER, free(&[b])), Outcome::Released(0));
    assert_eq!(r.monitor.active.len(), 0);
    assert_eq!(r.heap.returned, [(KEY, BusAddr(b.address))]);
    r.s.with_bus(|bus| {
        let bytes = bus.region(BusAddr(b.address));
        assert!(bytes[..8192].iter().all(|v| *v == 0));
        assert!(bytes[8192..].iter().all(|v| *v == 0xa5));
    });
    r.stop().unwrap();
}
#[test]
fn repeat_allocation_and_status() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    let Request::Allocate(a) = ALLOC else {
        unreachable!()
    };
    let Outcome::Allocated(0, 7, b) = r.request(PEER, ALLOC) else {
        unreachable!()
    };
    let next = Request::Allocate(wire::Allocate {
        bytes: 10,
        sequence: 9,
        ..a
    });
    assert_eq!(r.request(PEER, next), Outcome::Allocated(0, 9, b));
    assert_eq!(r.c.client(0).unwrap().sequence(), Some(9));
    assert_eq!(r.monitor.calls.len(), 1);
    assert_eq!(r.heap.allocated.len(), 1);
    let zero = Request::Allocate(wire::Allocate { bytes: 0, ..a });
    assert_eq!(
        r.request(PEER, zero),
        Outcome::Rejected(code::MALFORMED_MSG)
    );
    r.stop().unwrap();
    assert_eq!(r.heap.returned.len(), 1);
}
#[test]
fn query_only_and_ambiguous_client() {
    fixture!(
        r,
        Profile {
            maximum: 0,
            policy: Policy::Boot,
            ..PROFILE
        },
        Profile {
            key: Key {
                processor: Processor::Audio,
                ..KEY
            },
            vmid: 12,
            ..PROFILE
        }
    );
    r.start().unwrap();
    assert_eq!(r.request(PEER, QUERY), Outcome::Rejected(code::INVALID_ID));
    let query = Request::Query(wire::Query {
        client: KEY.client,
        processor: Some(KEY.processor),
    });
    assert_eq!(r.request(PEER, query), Outcome::Capacity(0, 0));
    assert_eq!(r.request(PEER, ALLOC), Outcome::Rejected(code::NO_MEMORY));
    assert_eq!(r.monitor.calls.len(), 0);
    r.stop().unwrap();
}
#[test]
fn distinct_peer_and_exact_extent_required() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    for request in [QUERY, ALLOC] {
        assert_eq!(
            r.request(PEER + 1, request),
            Outcome::Rejected(code::INVALID_ID)
        );
    }
    let Outcome::Allocated(_, _, b) = r.request(PEER, ALLOC) else {
        unreachable!()
    };
    assert_eq!(
        r.request(PEER + 1, free(&[b])),
        Outcome::Rejected(code::INVALID_ID)
    );
    for list in [
        &[][..],
        &[b, b],
        &[Block {
            address: b.address + 4096,
            ..b
        }],
        &[Block {
            bytes: b.bytes + 1,
            ..b
        }],
    ] {
        assert_eq!(
            r.request(PEER, free(list)),
            Outcome::Rejected(code::INVALID_ID)
        );
    }
    assert_eq!(r.monitor.calls.len(), 1);
    let entries = [b];
    let release = Release {
        blocks: Blocks::new(&entries).unwrap(),
        processor: None,
        client: None,
    };
    assert_eq!(
        r.request(PEER, Request::Free(release)),
        Outcome::Released(0)
    );
    assert_eq!(
        r.request(PEER, Request::Free(release)),
        Outcome::Rejected(code::INVALID_ID)
    );
    r.stop().unwrap();
}
#[test]
fn boot_and_retained_regions() {
    for policy in [Policy::Boot, Policy::Retain] {
        fixture!(r, Profile { policy, ..PROFILE });
        r.start().unwrap();
        assert_eq!(r.heap.allocated.len(), usize::from(policy == Policy::Boot));
        let Outcome::Allocated(_, _, block) = r.request(PEER, ALLOC) else {
            unreachable!()
        };
        assert_eq!(
            block.bytes,
            if policy == Policy::Boot {
                PROFILE.maximum
            } else {
                5001
            }
        );
        assert_eq!(r.request(PEER, free(&[block])), Outcome::Retained(0));
        r.c.before_shutdown(Processor::Modem).unwrap();
        r.powerup().unwrap();
        assert_eq!(r.heap.returned.len(), 0);
        r.stop().unwrap();
        assert_eq!(r.heap.returned.len(), 1);
    }
}
#[test]
fn restart_rebind_and_reconcile() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    let allocation = r.request(PEER, ALLOC);
    assert!(r.c.rebind(0, PEER + 1).is_err());
    r.c.before_shutdown(Processor::Modem).unwrap();
    r.c.rebind(0, PEER + 1).unwrap();
    assert_eq!(r.request(PEER, ALLOC), Outcome::Rejected(code::INVALID_ID));
    assert_eq!(r.request(PEER + 1, ALLOC), allocation);
    assert!(r.c.rebind(0, PEER + 2).is_err());
    r.powerup().unwrap();
    assert_eq!(r.heap.returned.len(), 0);
    r.c.before_shutdown(Processor::Modem).unwrap();
    assert!(r.c.before_shutdown(Processor::Modem).is_err());
    r.powerup().unwrap();
    assert_eq!(r.heap.returned.len(), 1);
    assert!(r.c.client(0).unwrap().lease().is_none());
    r.stop().unwrap();
}
#[test]
fn monitor_rejection_and_retry() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    r.heap.exhausted = true;
    assert_eq!(r.request(PEER, ALLOC), Outcome::Rejected(code::NO_MEMORY));
    r.monitor.fault = Some(Remote::Reject(3));
    assert_eq!(r.request(PEER, ALLOC), Outcome::Rejected(code::INTERNAL));
    assert_eq!(r.heap.returned.len(), 1);
    let Outcome::Allocated(_, _, block) = r.request(PEER, ALLOC) else {
        unreachable!()
    };
    r.monitor.fault = Some(Remote::Reject(8));
    assert_eq!(
        r.request(PEER, free(&[block])),
        Outcome::Rejected(code::INTERNAL)
    );
    assert_eq!(r.monitor.active.len(), 1);
    assert_eq!(r.heap.returned.len(), 1);
    assert_eq!(r.request(PEER, free(&[block])), Outcome::Released(0));
    r.stop().unwrap();
}
#[test]
fn interrupted_monitor_handoff_and_handback() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    r.monitor.fault = Some(Remote::Lost);
    r.submit(PEER, ALLOC);
    assert_eq!(
        r.service(),
        Err(Error::Device(Fault::Monitor(Kind::Timeout)))
    );
    assert_eq!(r.c.state(), State::Failed);
    assert_eq!(r.socket.outgoing.len(), 0);
    assert!(r.stop().is_err());
    let mut change = r.c.uncertain().unwrap();
    assert_eq!(change.target, Owner::Remote);
    change.index = 1;
    assert_eq!(
        r.c.resolve(r.s, change, Owner::Remote),
        Err(Error::Invalid(Invalid::Resolution))
    );
    r.c.resolve(r.s, r.c.uncertain().unwrap(), Owner::Remote)
        .unwrap();
    assert!(matches!(r.service(), Ok(Some(Outcome::Allocated(0, 7, _)))));
    assert_eq!(r.monitor.calls.len(), 1);
    r.monitor.fault = Some(Remote::Lost);
    assert!(r.stop().is_err());
    assert_eq!(r.monitor.active.len(), 0);
    assert_eq!(r.heap.returned.len(), 0);
    let change = r.c.uncertain().unwrap();
    assert_eq!(change.phase, State::Stopping);
    r.c.resolve(r.s, change, Owner::Host).unwrap();
    r.stop().unwrap();
    assert_eq!(r.heap.returned.len(), 1);
    assert_eq!(r.monitor.calls.len(), 2);
}
#[test]
fn failed_preallocation_and_stop() {
    fixture!(
        r,
        Profile {
            policy: Policy::Boot,
            ..PROFILE
        }
    );
    r.heap.exhausted = true;
    assert_eq!(r.start(), Err(Error::Device(Fault::Unavailable)));
    r.monitor.fault = Some(Remote::Gone);
    assert_eq!(r.start(), Err(Error::Gone));
    assert_eq!(r.c.uncertain().unwrap().phase, State::Preparing);
    r.c.resolve(r.s, r.c.uncertain().unwrap(), Owner::Host)
        .unwrap();
    r.start().unwrap();
    assert_eq!(r.heap.allocated.len(), 1);
    r.monitor.fault = Some(Remote::Reject(10));
    assert_eq!(r.stop(), Err(Error::Device(Fault::Service(10))));
    r.stop().unwrap();
    assert_eq!(r.heap.returned.len(), 1);
}
#[test]
fn cancellation_before_grant_and_after_publication() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    r.submit(PEER, ALLOC);
    r.monitor.latency = us(50);
    assert!(
        r.s.run_within(
            us(5),
            r.c.service(
                &mut r.monitor,
                &mut r.heap,
                &mut r.socket,
                r.s,
                &mut [0; wire::MAX_REQUEST]
            )
        )
        .is_none()
    );
    assert_eq!(r.heap.allocated.len(), 1);
    assert_eq!(r.monitor.calls.len(), 0);
    r.socket.busy = 4;
    assert!(
        r.s.run_within(
            us(70),
            r.c.service(
                &mut r.monitor,
                &mut r.heap,
                &mut r.socket,
                r.s,
                &mut [0; wire::MAX_REQUEST]
            )
        )
        .is_none()
    );
    assert_eq!(r.monitor.calls.len(), 1);
    assert!(r.c.pending().is_some());
    assert_eq!(r.heap.allocated.len(), 1);
    let result = r.service().unwrap();
    assert!(matches!(result, Some(Outcome::Allocated(0, 7, _))));
    assert_eq!(r.monitor.calls.len(), 1);
    r.stop().unwrap();
}
#[test]
fn bounded_send_failure_and_forced_disconnect() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    r.socket.busy = 100;
    r.submit(PEER, ALLOC);
    assert!(matches!(
        r.service(),
        Err(Error::Timeout {
            waiting_for: Wait::Reply,
            ..
        })
    ));
    r.socket.fault = Some(Kind::Gone);
    assert_eq!(r.service(), Err(Error::Gone));
    assert!(r.stop().is_err());
    r.c.disconnect(PEER + 1).unwrap();
    assert!(r.c.pending().is_some());
    r.c.disconnect(PEER).unwrap();
    assert!(r.c.pending().is_none());
    r.stop().unwrap();
    assert_eq!(r.heap.returned.len(), 1);
}
#[test]
fn malformed_datagrams() {
    fixture!(r, PROFILE);
    r.start().unwrap();
    assert!(r.socket.post(PEER, &[7]).unwrap());
    assert_eq!(
        r.c.receive(&mut r.socket, &mut [0; 10]),
        Err(Error::Invalid(Invalid::Storage))
    );
    assert_eq!(
        r.c.receive(&mut r.socket, &mut [0; wire::MAX_REQUEST]),
        Ok(Event::Ignored)
    );
    let mut raw = packet(ALLOC, 8);
    raw.truncate(10);
    assert!(r.socket.post(PEER, &raw).unwrap());
    assert_eq!(
        r.service(),
        Ok(Some(Outcome::Rejected(code::MALFORMED_MSG)))
    );
    r.socket.outgoing.clear();
    let mut raw = [0; 7];
    Header::request(9, 0x99).write(&mut raw, 0).unwrap();
    assert!(r.socket.post(PEER, &raw).unwrap());
    assert_eq!(
        r.service(),
        Ok(Some(Outcome::Rejected(code::NOT_SUPPORTED)))
    );
    let (_, reply) = r.socket.outgoing.pop_front().unwrap();
    assert_eq!(
        Message::parse(&reply).unwrap().status(),
        Ok(Status::failure(code::NOT_SUPPORTED))
    );
    assert_eq!(r.monitor.calls.len(), 0);
    r.stop().unwrap();
}
#[test]
fn fixed_preallocated_pool() {
    let s = world();
    let mut client = [Client::new(Profile {
        policy: Policy::Boot,
        ..PROFILE
    })];
    let mut scratch = s.alloc(192, 64);
    let mut c = Controller::new(&mut client, &mut scratch, CONFIG).unwrap();
    let mut monitor = qcom_memshare_model::Model::new(&s);
    let mut buffers = [Reservation::new(KEY, s.alloc(12288, 4096))];
    let mut pool = Fixed::new(&mut buffers).unwrap();
    s.run(c.start(&mut monitor, &mut pool, &s)).unwrap();
    assert_eq!(pool.available(), 0);
    s.run(c.stop(&mut monitor, &mut pool, &s)).unwrap();
    assert_eq!(pool.available(), 1);
    assert!(buffers.into_iter().next().unwrap().into_buffer().is_some());
}
#[test]
fn impossible_profile_and_scratch() {
    let s = world();
    let mut scratch = s.alloc(192, 64);
    let mut clients = [Client::new(PROFILE), Client::new(PROFILE)];
    assert!(matches!(
        Controller::new(&mut clients, &mut scratch, CONFIG),
        Err(Error::Invalid(Invalid::Profile))
    ));
    for vmid in [scm::memory::HLOS, 64, 255] {
        assert!(matches!(
            Controller::new(
                &mut [Client::new(Profile { vmid, ..PROFILE })],
                &mut scratch,
                CONFIG
            ),
            Err(Error::Invalid(Invalid::Profile))
        ));
    }
    let mut short = s.alloc(191, 64);
    assert!(matches!(
        Controller::new(&mut clients[..1], &mut short, CONFIG),
        Err(Error::Invalid(Invalid::Scratch))
    ));
}
#[test]
fn overlap_rejected_before_touching_payload() {
    let s = world();
    let mut scratch = HostDma::new([0u8; 12288], BusAddr(0x1000));
    let mut clients = [Client::new(Profile {
        policy: Policy::Boot,
        ..PROFILE
    })];
    let mut c = Controller::new(&mut clients, &mut scratch, CONFIG).unwrap();
    let mut slots = [Reservation::new(
        KEY,
        HostDma::new([0xa5; 12288], BusAddr(0x3000)),
    )];
    let mut pool = Fixed::new(&mut slots).unwrap();
    let mut monitor = scm_model::Model::default();
    assert_eq!(
        s.run(c.start(&mut monitor, &mut pool, &s)),
        Err(Error::Device(Fault::Pool))
    );
    assert_eq!(pool.available(), 1);
    assert_eq!(monitor.calls.len(), 0);
    s.run(c.stop(&mut monitor, &mut pool, &s)).unwrap();
}
#[test]
fn future_sizes_and_send() {
    let mut scratch = HostDma::new([0u8; 256], BusAddr(0x1000));
    let mut clients = [Client::new(PROFILE)];
    let mut c = Controller::new(&mut clients, &mut scratch, CONFIG).unwrap();
    let mut pool = Fixed::new(&mut []).unwrap();
    let mut monitor = scm_model::Model::default();
    let mut socket = Socket::new(1, wire::MAX_REQUEST);
    let mut rx = [0; wire::MAX_REQUEST];
    {
        let f = c.start(&mut monitor, &mut pool, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.wait_request(&mut socket, &NopHal, &mut rx, CONFIG.reply);
        hw::testing::assert_send(&f);
        println!("wait_request {}", size_of_val(&f));
    }
    {
        let f = c.service(&mut monitor, &mut pool, &mut socket, &NopHal, &mut rx);
        hw::testing::assert_send(&f);
        println!("service {}", size_of_val(&f));
    }
    {
        let f = c.answer(&mut monitor, &mut pool, &NopHal);
        hw::testing::assert_send(&f);
        println!("answer {}", size_of_val(&f));
    }
    {
        let f = c.flush(&mut socket, &NopHal);
        hw::testing::assert_send(&f);
        println!("flush {}", size_of_val(&f));
    }
    {
        let f = c.after_powerup(&mut monitor, &mut pool, &NopHal, Processor::Modem);
        hw::testing::assert_send(&f);
        println!("restart {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut monitor, &mut pool, &NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn bounded_allocation(size in 1u32..=u32::MAX,seq:u32){
        fixture!(r,PROFILE);
        r.start().unwrap();
        let Request::Allocate(a)=ALLOC else{unreachable!()};
        let request=Request::Allocate(wire::Allocate{bytes:size,sequence:seq,..a});
        let Outcome::Allocated(_,sequence,b)=r.request(PEER,request)else{unreachable!()};
        prop_assert_eq!(sequence,seq);
        prop_assert_eq!(b.bytes,size.min(PROFILE.maximum));
        prop_assert_eq!(b.address%4096,0);
        r.stop().unwrap();
    }
}

#[test]
fn all_processors_on_a_replaced_edge_must_be_fenced() {
    let audio = Profile {
        peer: PEER + 1,
        key: Key {
            processor: Processor::Audio,
            ..KEY
        },
        ..PROFILE
    };
    fixture!(r, PROFILE, audio);
    r.start().unwrap();
    let mut rx = [0; wire::MAX_REQUEST];
    let mut old = ipc_model::Boot::new(&mut r.socket, 0);
    assert_eq!(r.c.receive(&mut old, &mut rx), Ok(Event::Idle));
    old.port.post(PEER, &packet(ALLOC, 8)).unwrap();
    assert_eq!(r.c.receive(&mut old, &mut rx), Ok(Event::Queued));
    old.generation = Some(1);
    assert_eq!(
        r.s.run(r.c.service(&mut r.monitor, &mut r.heap, &mut old, r.s, &mut rx)),
        Err(Error::Gone)
    );
    assert_eq!(r.monitor.calls.len(), 0);
    assert!(r.c.retired());
    r.c.disconnect(PEER).unwrap();
    r.c.before_shutdown(Processor::Modem).unwrap();
    assert!(r.c.retired());
    assert_eq!(r.c.receive(&mut old, &mut rx), Err(Error::Gone));
    r.c.before_shutdown(Processor::Audio).unwrap();
    assert!(!r.c.retired());
    assert_eq!(r.c.receive(&mut old, &mut rx), Ok(Event::Idle));
    // Losing the new transport before after_powerup needs a fresh fence.
    old.generation = None;
    assert_eq!(r.c.receive(&mut old, &mut rx), Err(Error::Gone));
    assert!(r.powerup().is_err());
    r.c.before_shutdown(Processor::Audio).unwrap();
    r.c.before_shutdown(Processor::Modem).unwrap();
    r.powerup().unwrap();
    r.s.run(r.c.after_powerup(&mut r.monitor, &mut r.heap, r.s, Processor::Audio))
        .unwrap();
    assert_eq!(
        r.request(PEER, QUERY),
        Outcome::Capacity(0, PROFILE.maximum)
    );
    r.stop().unwrap();
}
/// The modem's QMC and IMS clients on the SM8850.
#[test]
fn shared_memory_stays_with_the_host() {
    let sim = world();
    let mut clients = [Client::new(PROFILE).shared()];
    let mut scratch = sim.alloc(qcom_memshare::SCRATCH, 64);
    let mut r = common::Rig::new(&sim, &mut clients, &mut scratch);
    r.start().unwrap();
    assert!(r.c.shared(0).is_none());
    let Outcome::Allocated(0, 7, b) = r.request(PEER, ALLOC) else {
        unreachable!()
    };
    let call = &r.monitor.calls[0];
    assert_eq!(call.owners, 1 << 3);
    assert_eq!(call.grants, [(3, 6), (u32::from(PROFILE.vmid), 6)]);
    sim.with_bus(|bus| bus.region_mut(BusAddr(b.address))[..4].fill(0x39));
    let memory = r.c.shared(0).unwrap();
    memory.sync_for_cpu(0, 4);
    assert_eq!(memory.read_u32_le(0), 0x3939_3939);
    // A lost answer leaves the owner open, so the host loses it as well.
    r.monitor.fault = Some(Remote::Lost);
    r.submit(PEER, free(&[b]));
    assert!(r.service().is_err());
    let change = r.c.uncertain().unwrap();
    r.c.resolve(&sim, change, Owner::Host).unwrap();
    assert!(r.c.shared(0).is_none());
    assert_eq!(r.service(), Ok(Some(Outcome::Released(0))));
    assert_eq!(r.monitor.calls[1].owners, 1 << 3 | 1 << PROFILE.vmid);
    assert_eq!(r.monitor.calls[1].grants, [(3, 7)]);
    assert!(r.monitor.shared.is_empty());
    r.stop().unwrap();
}
#[test]
fn an_offer_replaces_the_requested_size() {
    fixture!(r, PROFILE);
    assert_eq!(r.c.offer(1, None).unwrap_err().kind(), Kind::Invalid);
    for n in [0, PROFILE.maximum + 1] {
        assert_eq!(r.c.offer(0, Some(n)).unwrap_err().kind(), Kind::Invalid);
    }
    r.start().unwrap();
    r.c.offer(0, Some(5500)).unwrap();
    assert_eq!(r.request(PEER, QUERY), Outcome::Capacity(0, 5500));
    // More than the 5001 bytes it asks for.
    let Outcome::Allocated(_, _, b) = r.request(PEER, ALLOC) else {
        unreachable!()
    };
    assert_eq!(b.bytes, 5500);
    r.c.offer(0, None).unwrap();
    assert_eq!(r.request(PEER, QUERY), Outcome::Capacity(0, 6000));
    assert_eq!(r.request(PEER, ALLOC), Outcome::Allocated(0, 7, b));
    r.stop().unwrap();
}

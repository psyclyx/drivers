//! Exclusive handoff survives channel closure, cancellation and ambiguous DMA visibility.
mod common;
use aoc_usb::{
    Direction::{Capture, Playback},
    Error, Fault, Invalid, Loan, Session, State, Unsupported, Wait,
    wire::MAX_COMMAND,
};
use aoc_usb_model::{Fault as Inject, Model};
use common::*;
use hw::{Barrier, BusAddr, Hal, NopHal, Timeout, time::us};
use usb::host::{DeviceHandle, IsochOffload, IsochRing, TransferError};

type Change = fn(&mut IsochRing<()>);
const SLOT: DeviceHandle = DeviceHandle(DEVICE.slot);

#[derive(Default)]
struct Host {
    held: Vec<(DeviceHandle, u8)>,
    modify: Option<fn(&mut IsochRing<()>)>,
    fail: Option<TransferError>,
    slow: bool,
}
impl IsochOffload for Host {
    type Speed = ();
    fn dcbaa_addr(&self) -> BusAddr {
        BusAddr(0x8000)
    }
    fn lend_isoch(
        &mut self,
        _: &(impl Barrier + ?Sized),
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<IsochRing<()>, TransferError> {
        if let Some(e) = self.fail.take() {
            return Err(e);
        }
        assert!(!self.held.contains(&(dev, endpoint)));
        self.held.push((dev, endpoint));
        let mut ring = IsochRing {
            slot: dev.0,
            endpoint,
            dci: (endpoint & 15) * 2 + (endpoint >> 7),
            speed: (),
            first: BusAddr(u64::from(endpoint) * 0x10000),
            segments: RING.segments,
            per_segment: RING.per_segment,
            max_packet: RING.max_packet,
            cycle: RING.cycle,
            free: RING.free,
        };
        if let Some(f) = self.modify.take() {
            f(&mut ring);
        }
        Ok(ring)
    }
    async fn reclaim_isoch<H: Hal>(
        &mut self,
        h: &H,
        dev: DeviceHandle,
        endpoint: u8,
    ) -> Result<(), TransferError> {
        if let Some(e) = self.fail.take() {
            return Err(e);
        }
        if self.slow {
            hw::wait::delay(h, us(5)).await;
        }
        let i = self
            .held
            .iter()
            .position(|&ep| ep == (dev, endpoint))
            .unwrap();
        self.held.remove(i);
        Ok(())
    }
}

fn setup() -> (S, Model, Session, Host) {
    let (s, mut peer) = world();
    let mut state = Session::new(config());
    let host = Host::default();
    {
        let mut bytes = [0; MAX_COMMAND];
        let mut c = state.bind(&mut peer, &mut bytes);
        s.run(c.start(&s, Some(host.dcbaa_addr()))).unwrap();
        s.run(c.notify(&s, DEVICE, true)).unwrap();
    }
    assert_eq!(state.counter(), 2);
    assert!(state.connected(SLOT.0));
    (s, peer, state, host)
}

#[test]
fn independent_directions_require_fresh_descriptors_after_disable() {
    let (s, mut peer, mut state, mut host) = setup();
    let mut bytes = [0; MAX_COMMAND];
    let mut c = state.bind(&mut peer, &mut bytes);
    s.run(c.offload(&s, true)).unwrap();
    for ep in [0x81, 1] {
        let ring = s.run(c.lend(&s, &mut host, SLOT, ep)).unwrap();
        assert_eq!(ring.endpoint, ep);
    }
    assert_eq!(
        s.run(c.lend(&s, &mut host, SLOT, 2)),
        Err(Invalid::Loan.into())
    );
    assert_eq!(s.run(c.ring(&s, Capture, RING)), Err(Invalid::Loan.into()));
    assert_eq!(
        s.run(c.notify(&s, DEVICE, false)),
        Err(Invalid::Loan.into())
    );
    assert_eq!(
        s.run(c.reclaim(&s, &mut host, Capture)),
        Err(Invalid::Loan.into())
    );
    s.run(c.offload(&s, false)).unwrap();
    for dir in [Capture, Playback] {
        assert!(!c.loan(dir).unwrap().published);
        s.run(c.reclaim(&s, &mut host, dir)).unwrap();
    }
    assert_eq!(s.run(c.offload(&s, true)), Err(Invalid::Loan.into()));
    s.run(c.lend(&s, &mut host, SLOT, 2)).unwrap();
    assert_eq!(s.run(c.offload(&s, true)), Err(Invalid::Loan.into()));
    s.run(c.lend(&s, &mut host, SLOT, 0x83)).unwrap();
    s.run(c.offload(&s, true)).unwrap();
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.run(c.connect(&s)), Err(Invalid::Loan.into()));
    s.run(c.reclaim(&s, &mut host, Playback)).unwrap();
    s.run(c.reclaim(&s, &mut host, Capture)).unwrap();
    assert_eq!(host.held, []);
    s.run(c.start(&s, None)).unwrap();
}

#[test]
fn malformed_handoffs_keep_hcd_reservation_without_publication() {
    let (s, mut peer, mut state, mut host) = setup();
    let mut bytes = [0; MAX_COMMAND];
    let mut c = state.bind(&mut peer, &mut bytes);
    for ep in [0, 0x80, 0x10, 0xff] {
        assert_eq!(
            s.run(c.lend(&s, &mut host, SLOT, ep)),
            Err(Invalid::Ring.into())
        );
    }
    assert_eq!(
        s.run(c.lend(&s, &mut host, DeviceHandle(1), 1)),
        Err(Invalid::Device.into())
    );
    host.fail = Some(TransferError::Busy);
    assert_eq!(
        s.run(c.lend(&s, &mut host, SLOT, 1)),
        Err(Fault::Host(TransferError::Busy).into())
    );
    assert!(host.held.is_empty() && c.loan(Playback).is_none());
    let bad: [(Change, Error); 5] = [
        (|r| r.first = BusAddr(1 << 32), Unsupported::Address.into()),
        (|r| r.slot = 1, Invalid::Ring.into()),
        (|r| r.dci = 0, Invalid::Ring.into()),
        (|r| r.free -= 1, Invalid::Ring.into()),
        (|r| r.segments = u32::MAX, Invalid::Ring.into()),
    ];
    for (modify, error) in bad {
        host.modify = Some(modify);
        assert_eq!(s.run(c.lend(&s, &mut host, SLOT, 1)), Err(error));
        assert_eq!(
            c.loan(Playback),
            Some(Loan {
                device: SLOT,
                endpoint: 1,
                published: false
            })
        );
        assert_eq!(s.run(c.offload(&s, true)), Err(Invalid::Loan.into()));
        s.run(c.reclaim(&s, &mut host, Playback)).unwrap();
    }
    assert_eq!(peer.requests().len(), 4);
}

#[test]
fn cancelled_send_then_reclaim_across_borrows() {
    let (s, mut peer, mut state, mut host) = setup();
    peer.stale(&[0xaa]);
    let mut bytes = [0; MAX_COMMAND];
    {
        let mut c = state.bind(&mut peer, &mut bytes);
        assert!(
            s.run_within(us(1), c.lend(&s, &mut host, SLOT, 0x8f))
                .is_none()
        );
    }
    assert_eq!(state.state(), State::Ready);
    assert!(!state.loan(Capture).unwrap().published);
    assert_eq!(peer.requests().len(), 4);
    host.fail = Some(TransferError::ControllerGone);
    assert_eq!(
        s.run(state.reclaim(&s, &mut host, Capture)),
        Err(Error::Gone)
    );
    let timeout = Timeout::new(us(3));
    host.fail = Some(TransferError::Timeout(timeout));
    assert_eq!(
        s.run(state.reclaim(&s, &mut host, Capture)),
        Err(Error::Timeout {
            waiting_for: Wait::Host,
            timeout
        })
    );
    host.slow = true;
    assert!(
        s.run_within(us(1), state.reclaim(&s, &mut host, Capture))
            .is_none()
    );
    assert!(state.loan(Capture).is_some());
    s.run(state.reclaim(&s, &mut host, Capture)).unwrap();
    assert_eq!(host.held, []);
}

#[test]
fn cancelled_reply_blocks_release_until_positive_disable_or_reset() {
    for reset in [false, true] {
        let (s, mut peer, mut state, mut host) = setup();
        peer.inject(4, Inject::Silence);
        peer.inject(5, Inject::Reject(-22));
        let mut bytes = [0; MAX_COMMAND];
        {
            let mut c = state.bind(&mut peer, &mut bytes);
            assert!(
                s.run_within(us(1), c.lend(&s, &mut host, SLOT, 1))
                    .is_none()
            );
        }
        assert_eq!(state.counter(), 3);
        assert_eq!(state.state(), State::Pending);
        assert!(state.loan(Playback).unwrap().published);
        assert!(peer.rings[1].is_some());
        assert_eq!(
            s.run(state.reclaim(&s, &mut host, Playback)),
            Err(Invalid::Loan.into())
        );
        let mut c = state.bind(&mut peer, &mut bytes);
        assert_eq!(c.host_sleep(Some(SLOT), None), Err(Invalid::State.into()));
        assert_eq!(s.run(c.stop(&s)), Err(Fault::Reply(-22).into()));
        assert!(c.loan(Playback).unwrap().published);
        if reset {
            state.after_reset(&s);
        } else {
            s.run(c.stop(&s)).unwrap();
        }
        s.run(state.reclaim(&s, &mut host, Playback)).unwrap();
        assert_eq!(host.held, []);
    }
}

struct LostDoorbell<'a>(&'a mut Model);
impl ipc::Packet for LostDoorbell<'_> {
    type Error = hw::Kind;
    fn try_send(&mut self, bytes: &[u8]) -> Result<bool, hw::Kind> {
        assert!(self.0.try_send(bytes)?);
        Err(hw::Kind::Gone)
    }
    fn try_recv(&mut self, bytes: &mut [u8]) -> Result<Option<usize>, hw::Kind> {
        self.0.try_recv(bytes)
    }
}

#[test]
fn failure_after_advancing_dma_producer_is_ambiguous() {
    let (s, mut peer, mut state, mut host) = setup();
    let mut bytes = [0; MAX_COMMAND];
    let mut c = state.bind(LostDoorbell(&mut peer), &mut bytes);
    assert_eq!(s.run(c.lend(&s, &mut host, SLOT, 1)), Err(Error::Gone));
    assert!(peer.rings[1].is_some());
    assert_eq!(state.state(), State::Pending);
    assert!(state.loan(Playback).unwrap().published);
    s.run(state.bind(&mut peer, &mut bytes).stop(&s)).unwrap();
    s.run(state.reclaim(&s, &mut host, Playback)).unwrap();
    assert!(!peer.host);
}

#[test]
fn handoff_futures_are_send() {
    fn measured(name: &str, f: impl Future + Send) {
        hw::testing::assert_send(&f);
        println!("{name} {}", size_of_val(&f));
        drop(f);
    }
    let (_, mut peer, mut state, mut host) = setup();
    let mut bytes = [0; MAX_COMMAND];
    let mut c = state.bind(&mut peer, &mut bytes);
    measured("lend", c.lend(&NopHal, &mut host, SLOT, 1));
    measured("reclaim", c.reclaim(&NopHal, &mut host, Playback));
}

#[test]
fn removal_keeps_every_possible_firmware_reference_pinned() {
    let run = |remove_at| {
        let (s, mut peer) = world_with(aoc_usb_model::ModelConfig {
            remove_at,
            latency: 1,
            tx_full: 1,
        });
        let mut host = Host::default();
        let mut state = Session::new(config());
        let mut bytes = [0; MAX_COMMAND];
        let outcome: aoc_usb::Result<()> = s.run(async {
            let mut c = state.bind(&mut peer, &mut bytes);
            c.start(&s, None).await?;
            c.notify(&s, DEVICE, true).await?;
            c.offload(&s, true).await?;
            c.lend(&s, &mut host, SLOT, 0x81).await?;
            c.lend(&s, &mut host, SLOT, 1).await?;
            c.offload(&s, false).await?;
            c.reclaim(&s, &mut host, Capture).await?;
            c.reclaim(&s, &mut host, Playback).await?;
            c.notify(&s, DEVICE, false).await?;
            c.stop(&s).await
        });
        for dir in [Capture, Playback] {
            if peer.offloading && peer.rings[dir as usize].is_some() {
                assert!(state.loan(dir).unwrap().published);
                assert_eq!(
                    s.run(state.reclaim(&s, &mut host, dir)),
                    Err(Invalid::Loan.into())
                );
            }
        }
        // Removal recovery only after the firmware and DMA are stopped.
        state.after_reset(&s);
        for dir in [Capture, Playback] {
            if state.loan(dir).is_some() {
                s.run(state.reclaim(&s, &mut host, dir)).unwrap();
            }
        }
        assert_eq!(host.held, []);
        (outcome, peer.operations())
    };
    let (ok, n) = run(None);
    ok.unwrap();
    println!("{n} queue operations");
    for i in 0..n {
        assert_eq!(run(Some(i)), (Err(Error::Gone), i + 1));
    }
}

fn port<P>(port: P, generation: Option<u64>) -> ipc_model::Boot<P> {
    ipc_model::Boot { port, generation }
}

#[test]
fn generation_change_is_rejected_before_reserving_the_endpoint() {
    for (initial, other) in [(None, Some(0)), (Some(0), None), (Some(u64::MAX), Some(0))] {
        let (s, mut peer) = world();
        let mut state = Session::new(config());
        let mut host = Host::default();
        let mut bytes = [0; MAX_COMMAND];
        {
            let mut c = state.bind(port(&mut peer, initial), &mut bytes);
            s.run(c.start(&s, None)).unwrap();
            s.run(c.notify(&s, DEVICE, true)).unwrap();
        }
        let next = state.counter();
        let calls = peer.operations();
        {
            let mut c = state.bind(port(&mut peer, other), &mut bytes);
            assert!(!c.current());
            assert_eq!(c.host_sleep(Some(SLOT), None), Err(Error::Gone));
            assert_eq!(s.run(c.lend(&s, &mut host, SLOT, 1)), Err(Error::Gone));
            assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
            assert_eq!(host.held, []);
        }
        assert_eq!(peer.operations(), calls);
        assert_eq!(state.counter(), next);
        assert_eq!(state.generation(), initial);
        assert_eq!(state.loan(Playback), None);
        assert_eq!(state.state(), State::Ready);
        s.run(state.bind(port(&mut peer, initial), &mut bytes).stop(&s))
            .unwrap();
        assert_eq!(state.generation(), initial);
        state.after_reset(&s);
        assert_eq!(state.generation(), None);
        assert!(state.bind(port(&mut peer, other), &mut bytes).current());
    }
}

#[test]
fn sleep_requires_exact_active_stream_loans_and_reclaim_before_suspend() {
    use aoc_usb::HostSleep::{KeepRunning, Suspend};
    let (s, mut peer, mut state, mut host) = setup();
    let mut bytes = [0; MAX_COMMAND];
    let mut c = state.bind(&mut peer, &mut bytes);
    assert_eq!(c.host_sleep(None, None), Ok(Suspend));
    assert_eq!(c.host_sleep(Some(SLOT), None), Err(Invalid::Loan.into()));
    s.run(c.offload(&s, true)).unwrap();
    assert_eq!(c.host_sleep(None, None), Err(Invalid::Loan.into()));
    assert_eq!(c.host_sleep(Some(SLOT), None), Err(Invalid::Loan.into()));
    s.run(c.lend(&s, &mut host, SLOT, 1)).unwrap();
    assert_eq!(c.host_sleep(Some(SLOT), None), Ok(KeepRunning));
    assert_eq!(
        c.host_sleep(Some(DeviceHandle(0)), None),
        Err(Invalid::Device.into())
    );
    assert_eq!(
        c.host_sleep(Some(SLOT), Some(SLOT)),
        Err(Invalid::Loan.into())
    );
    s.run(c.lend(&s, &mut host, SLOT, 0x81)).unwrap();
    assert_eq!(c.host_sleep(None, Some(SLOT)), Ok(KeepRunning));
    assert_eq!(c.host_sleep(Some(SLOT), Some(SLOT)), Ok(KeepRunning));
    s.run(c.offload(&s, false)).unwrap();
    assert_eq!(c.host_sleep(None, None), Err(Invalid::Loan.into()));
    assert_eq!(c.host_sleep(None, Some(SLOT)), Err(Invalid::Loan.into()));
    s.run(c.reclaim(&s, &mut host, Playback)).unwrap();
    assert_eq!(c.host_sleep(None, None), Err(Invalid::Loan.into()));
    s.run(c.reclaim(&s, &mut host, Capture)).unwrap();
    assert_eq!(c.host_sleep(None, None), Ok(Suspend));
}

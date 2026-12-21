//! Command acknowledgements govern context, ring and DCBAA reuse.
use super::{
    DeviceSpeed, HostController, S, Segment, Transfer, TransferError, VirtualDevice, attach, audit,
    bring_up, loopback, world, world_n,
};
use core::{
    pin::pin,
    task::{Context, Waker},
};
use hw::{DmaBuffer, time::ms};
use usb::{SetupPacket, Speed, Topology, host::EndpointInfo};
use xhci::CompletionCode;
use xhci_model::Fault;

#[test]
fn clear_without_a_stall_resets_the_toggle_on_an_idle_endpoint() {
    let (s, mut host, mut root, mut scratch) = world();
    attach(&s, 1, DeviceSpeed::High);
    let (_, dev, _) = bring_up(&s, &mut host, &mut root, &mut scratch)
        .pop()
        .unwrap();
    let id = dev.handle;
    let req = Transfer::new(0x81, Segment::new(scratch.bus_addr(), 16), 20);
    let t = ms(50);
    let setup = SetupPacket::clear_endpoint_halt(0x81);
    loopback(&s, &mut host, &dev, 128, 21).unwrap();
    host.submit(&s, id, req).unwrap();
    assert_eq!(
        s.run(host.control(&s, id, setup, None, t)),
        Err(TransferError::Busy)
    );
    s.run(host.cancel(&s, id, 0x81, t)).unwrap();
    let index = s.with_device(|m, _| m.records.len());
    s.run(usb::enumerate::clear_halt(
        &mut host,
        &s,
        &super::cfg(),
        &dev,
        0x81,
    ))
    .unwrap();
    let commands: Vec<_> = s.with_device(|m, _| {
        m.records[index..]
            .iter()
            .filter_map(|r| match r {
                xhci_model::Record::Command { trb_type, .. } => Some(*trb_type),
                _ => None,
            })
            .collect()
    });
    assert_eq!(commands, [15, 12]);
    loopback(&s, &mut host, &dev, 128, 30).unwrap();
    s.run(host.control(&s, id, setup, None, t)).unwrap();
    reject_next(&s);
    assert!(s.run(host.reset_endpoint(&s, id, 0x81, t)).is_err());
    assert_eq!(host.submit(&s, id, req), Err(TransferError::Stall));
    s.run(host.reset_endpoint(&s, id, 0x81, t)).unwrap();
    loopback(&s, &mut host, &dev, 64, 73).unwrap();
    audit(&s, &host);
}

fn reject_next(sim: &S) {
    sim.with_device(|m, _| {
        m.inject(Fault::ForceNextCommandCode(
            CompletionCode::ResourceError.raw(),
        ));
    });
}

#[test]
fn failed_set_dequeue_leaves_the_td_available_for_retry() {
    let (s, mut host, mut root, mut scratch) = world();
    attach(&s, 1, DeviceSpeed::High);
    let (_, dev, _) = bring_up(&s, &mut host, &mut root, &mut scratch)
        .pop()
        .unwrap();
    let id = dev.handle;
    let t = ms(50);
    let input = Transfer::new(0x81, Segment::new(scratch.bus_addr(), 16), 22);
    host.submit(&s, id, input).unwrap();
    s.tick();
    s.advance(ms(1));
    {
        let mut stop = pin!(host.cancel_transfer(&s, id, 0x81, 22, t));
        assert!(
            stop.as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
        s.tick();
        s.advance(ms(1));
        reject_next(&s);
        assert_eq!(
            s.run(stop),
            Err(TransferError::Host(CompletionCode::ResourceError.raw()))
        );
    }
    assert!(!host.requires_reset());
    assert_eq!(s.run(host.cancel_transfer(&s, id, 0x81, 22, t)), Ok(true));
    assert_eq!(s.run(host.cancel_transfer(&s, id, 0x81, 22, t)), Ok(false));
    loopback(&s, &mut host, &dev, 144, 19).unwrap();
    audit(&s, &host);
}

#[test]
fn failed_slot_release_and_endpoint_changes_preserve_ownership() {
    let (s, mut host, mut root, mut scratch) = world();
    attach(&s, 1, DeviceSpeed::High);
    let (_, dev, cfg) = bring_up(&s, &mut host, &mut root, &mut scratch)
        .pop()
        .unwrap();
    let id = dev.handle;
    let endpoints: Vec<_> = cfg
        .endpoints()
        .iter()
        .map(|ep| EndpointInfo {
            desc: ep.desc,
            companion: ep.companion,
        })
        .collect();
    let t = ms(50);
    loopback(&s, &mut host, &dev, 40, 21).unwrap();
    let input = Transfer::new(0x81, Segment::new(scratch.bus_addr(), 16), 20);
    host.submit(&s, id, input).unwrap();
    assert_eq!(
        s.run(host.configure_endpoints(&s, id, &[], t)),
        Err(TransferError::Busy)
    );
    s.run(host.cancel(&s, id, 0x81, t)).unwrap();
    let invalid = Err(TransferError::Unsupported);
    assert_eq!(
        s.run(host.configure_endpoints(&s, id, &[endpoints[0]; 2], t)),
        invalid
    );
    for address in [0, 0x80, 0x11, 0xff] {
        let mut ep = endpoints[0];
        ep.desc.address = address;
        assert_eq!(s.run(host.configure_endpoints(&s, id, &[ep], t)), invalid);
    }
    let rejected = Err(TransferError::Host(CompletionCode::ResourceError.raw()));
    reject_next(&s);
    assert_eq!(
        s.run(host.configure_endpoints(&s, id, &endpoints, t)),
        rejected
    );
    loopback(&s, &mut host, &dev, 120, 44).unwrap();
    s.run(host.configure_endpoints(&s, id, &endpoints, t))
        .unwrap();
    loopback(&s, &mut host, &dev, 40, 85).unwrap();
    reject_next(&s);
    assert_eq!(s.run(host.disable_device(&s, id, t)), rejected);
    assert_eq!(
        s.run(host.enable_device(&s, Topology::root(1), Speed::High, t)),
        Err(TransferError::Busy)
    );
    loopback(&s, &mut host, &dev, 144, 11).unwrap();
    s.run(host.disable_device(&s, id, t)).unwrap();
    assert_eq!(s.with_device(|m, _| m.slot_state(id.0)), None);
    audit(&s, &host);
}

#[test]
fn streams_are_retained_until_plain_endpoint_acknowledgement() {
    let (s, mut host, mut root, mut scratch) = world_n::<12, 64>();
    s.with_device(|m, _| m.attach(3, VirtualDevice::new(DeviceSpeed::Super).with_streams(4)));
    s.tick();
    let (_, dev, _) = bring_up(&s, &mut host, &mut root, &mut scratch)
        .pop()
        .unwrap();
    let id = dev.handle;
    let t = ms(50);
    let pair = [1, 0x81];
    let in_req = Transfer::new(0x81, Segment::new(scratch.bus_addr(), 16), 20);
    reject_next(&s);
    assert!(s.run(host.alloc_streams(&s, id, &pair, 4, t)).is_err());
    loopback(&s, &mut host, &dev, 10, 2).unwrap();
    assert_eq!(s.run(host.alloc_streams(&s, id, &pair, 4, t)), Ok(4));
    assert_eq!(
        s.run(host.configure_endpoints(&s, id, &[], t)),
        Err(TransferError::Busy)
    );
    host.submit_stream(&s, id, in_req, 3).unwrap();
    assert_eq!(
        s.run(host.free_streams(&s, id, &pair, t)),
        Err(TransferError::Busy)
    );
    s.run(host.cancel(&s, id, 0x81, t)).unwrap();
    reject_next(&s);
    assert!(s.run(host.free_streams(&s, id, &pair, t)).is_err());
    assert_eq!(host.submit(&s, id, in_req), Err(TransferError::Unsupported));
    host.submit_stream(&s, id, in_req, 4).unwrap();
    s.run(host.cancel(&s, id, 0x81, t)).unwrap();
    s.run(host.free_streams(&s, id, &[1, 1, 0x81], t)).unwrap();
    loopback(&s, &mut host, &dev, 65, 34).unwrap();
    audit(&s, &host);
}

#[test]
fn unknown_command_outcome_pins_dma_through_controller_reset() {
    for cancelled in [true, false] {
        let (s, mut host, mut root, mut scratch) = world();
        attach(&s, 1, DeviceSpeed::High);
        let (_, dev, _) = bring_up(&s, &mut host, &mut root, &mut scratch)
            .pop()
            .unwrap();
        let id = dev.handle;
        let t = ms(50);
        if cancelled {
            let mut f = pin!(host.disable_device(&s, id, t));
            assert!(
                f.as_mut()
                    .poll(&mut Context::from_waker(Waker::noop()))
                    .is_pending()
            );
        } else {
            s.with_device(|m, _| m.inject(Fault::DropNextCommandEvent));
            assert!(matches!(
                s.run(host.disable_device(&s, id, t)),
                Err(TransferError::Timeout(_))
            ));
        }
        s.advance(t);
        assert!(host.requires_reset());
        assert_eq!(
            s.run(host.enable_device(&s, Topology::root(1), Speed::High, t)),
            Err(TransferError::Busy)
        );
        assert_eq!(
            s.run(host.disable_device(&s, id, t)),
            Err(TransferError::Busy)
        );
        assert_eq!(
            s.run(host.configure_endpoints(&s, id, &[], t)),
            Err(TransferError::Busy)
        );
        s.run(host.controller().halt(&s)).unwrap();
        s.run(host.controller().reset(&s)).unwrap();
        audit(&s, &host);
    }
}

#[test]
fn short_control_data_does_not_reach_a_doorbell() {
    let (s, mut host, mut root, mut scratch) = world();
    attach(&s, 1, DeviceSpeed::Full);
    let (_, dev, _) = bring_up(&s, &mut host, &mut root, &mut scratch)
        .pop()
        .unwrap();
    let n = s.with_device(|m, _| m.records.len());
    let setup = SetupPacket::get_descriptor(1, 0, 0, 18);
    for data in [
        None,
        Some(Segment::new(scratch.bus_addr(), 17)),
        Some(Segment::new(hw::BusAddr(u64::MAX - 12), 18)),
    ] {
        assert_eq!(
            s.run(host.control(&s, dev.handle, setup, data, ms(50))),
            Err(TransferError::Unsupported)
        );
    }
    assert_eq!(n, s.with_device(|m, _| m.records.len()));
    loopback(&s, &mut host, &dev, 30, 0x23).unwrap();
    audit(&s, &host);
}

#[test]
fn replacement_during_host_sleep_retires_only_changed_root() {
    use xhci::regs::Portsc;
    let (s, mut host, mut root, mut scratch) = world();
    attach(&s, 1, DeviceSpeed::High);
    attach(&s, 3, DeviceSpeed::Super);
    let devices = bring_up(&s, &mut host, &mut root, &mut scratch);
    let old = devices[1].1.handle;
    assert_eq!(devices[1].0, 3);
    s.run(host.suspend(&s, |_| true)).unwrap();
    s.with_device(|m, bus| {
        m.gate_power();
        m.detach(3, bus);
        m.attach(3, VirtualDevice::new(DeviceSpeed::Super));
    });
    s.advance(ms(20));
    assert_eq!(s.run(host.resume(&s, false)), Ok(xhci::Resume::Retained));
    let status = host.controller().port(3).checked().unwrap();
    assert!(status.is_enabled() && status.is_set(Portsc::CSC));
    assert!(!status.retains_slot());
    assert_ne!(host.take_port_changes() & (1 << 3), 0);
    assert_eq!(s.with_device(|m, _| m.endpoint_state(old.0, 1)), Some(3));
    host.controller().port(3).clear_changes(Portsc::CHANGE_MASK);
    assert!(host.controller().port(3).checked().unwrap().retains_slot());
    assert_eq!(
        loopback(&s, &mut host, &devices[1].1, 64, 19),
        Err(TransferError::Disconnected)
    );
    assert_eq!(
        s.run(host.reset_device(&s, old, ms(10))),
        Err(TransferError::Disconnected)
    );
    assert!(s.run(host.suspend(&s, |_| false)).is_err());
    loopback(&s, &mut host, &devices[0].1, 128, 30).unwrap();
    reject_next(&s);
    assert!(s.run(host.disable_device(&s, old, ms(10))).is_err());
    assert_eq!(
        s.run(host.reset_device(&s, old, ms(10))),
        Err(TransferError::Disconnected)
    );
    s.run(host.disable_device(&s, old, ms(10))).unwrap();
    audit(&s, &host);
}

#[test]
fn failed_sleep_retires_unplugged_root_before_rollback() {
    let (s, mut host, mut root, mut scratch) = world();
    attach(&s, 1, DeviceSpeed::High);
    let (_, dev, _) = bring_up(&s, &mut host, &mut root, &mut scratch)
        .pop()
        .unwrap();
    s.with_device(|m, bus| m.detach(1, bus));
    s.tick();
    assert!(s.run(host.suspend(&s, |_| true)).is_err());
    assert!(!host.suspended());
    assert_eq!(
        s.run(host.reset_device(&s, dev.handle, ms(10))),
        Err(TransferError::Disconnected)
    );
    s.run(host.disable_device(&s, dev.handle, ms(10))).unwrap();
    audit(&s, &host);
}

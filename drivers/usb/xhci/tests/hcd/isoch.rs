//! Isochronous service intervals through the host and the DMA model.

use super::{
    DeviceSpeed, Host, HostController, IsochStart, ModelConfig, Polled, S, Transfer, TransferError,
    VirtualDevice, audit, bring_up, pattern, world_config,
};
use hw::{
    BusAddr, DmaBuffer, Instant, Segment,
    time::{ms, us},
};
use usb::{TransferFlags, host::DeviceHandle};
use xhci::{CompletionCode, Irq, Quirks};
use xhci_model::{Fault, Record};

fn endpoint(cfc: bool, ist: u8, quirks: Quirks) -> (S, Host, DeviceHandle) {
    let (s, mut host, mut root, mut scratch) = world_config(
        ModelConfig {
            cfc,
            isoch_threshold: ist,
            ..ModelConfig::default()
        },
        quirks,
    );
    s.with_device(|m, _| m.attach(1, VirtualDevice::new(DeviceSpeed::High).with_isoch()));
    s.tick();
    let dev = bring_up(&s, &mut host, &mut root, &mut scratch)[0].1.handle;
    let irq = host.controller().irq_handle(s.mmio(), false).take_irq();
    host.on_irq(&s, irq);
    assert!(!s.irq_asserted());
    (s, host, dev)
}

fn packet(addr: BusAddr, len: u32, token: u32) -> Transfer {
    Transfer {
        endpoint: 2,
        data: Segment::new(addr, len),
        token,
        flags: TransferFlags::NONE,
    }
}

fn doorbells(s: &S, dev: DeviceHandle) -> usize {
    s.with_device(|m, _| {
        m.records
            .iter()
            .filter(|e| **e == Record::Doorbell(dev.0, 4))
            .count()
    })
}

#[test]
fn frame_id_wrap_and_interrupt_budget() {
    let (s, mut host, dev) = endpoint(true, 1, Quirks::AVOID_BEI);
    s.advance_to(Instant::from_nanos(2_045_000_000));
    s.tick();
    let timing = host.isoch_timing(dev, 2).unwrap();
    assert_eq!(
        (timing.interval, timing.max_payload, timing.contiguous),
        (0, 1024, true)
    );
    assert_eq!(
        (timing.window.current(), timing.window.first()),
        (2045, 2047)
    );
    let mut out = s.alloc(1024, 64);
    out.write_bytes(0, &pattern(1024, 3));
    out.sync_for_device(0, 1024);
    let requests: [Transfer; 10] =
        core::array::from_fn(|i| packet(out.bus_addr_at(i * 64), 64, i as u32));
    let before = doorbells(&s, dev);
    host.submit_isoch_batch(&s, dev, &requests, IsochStart::Frame(2047))
        .unwrap();
    assert_eq!(doorbells(&s, dev), before + 1);
    s.tick();
    s.advance(us(1999));
    assert_eq!(host.poll(&s), Polled::Idle);
    s.advance(us(1));
    assert!(!s.irq_asserted());
    assert_eq!(host.poll(&s), Polled::Progress);
    assert_eq!(host.take_completion(dev, 2).unwrap().token, 0);
    assert_eq!(host.take_completion(dev, 2), None);
    s.advance(us(874));
    assert!(!s.irq_asserted());
    s.advance(us(1));
    assert!(s.irq_asserted());
    let irq = host.controller().irq_handle(s.mmio(), false).take_irq();
    assert_eq!(irq, Irq::Events);
    assert_eq!(host.on_irq(&s, irq), Polled::Progress);
    assert!(!s.irq_asserted());
    for token in 1..8 {
        let c = host.take_completion(dev, 2).unwrap();
        assert_eq!((c.token, c.transferred, c.status), (token, 64, Ok(())));
    }
    assert_eq!(host.take_completion(dev, 2), None);
    s.advance(us(125));
    assert_eq!(host.frame_number(), Some(0));
    assert!(!s.irq_asserted());
    s.advance(us(125));
    assert!(s.irq_asserted());
    host.poll(&s);
    for token in [8, 9] {
        assert_eq!(host.take_completion(dev, 2).unwrap().token, token);
    }
    assert_eq!(host.take_completion(dev, 2), None);
    audit(&s, &host);
}

#[test]
fn preflight_payload_and_contiguous_frame_capability() {
    let (s, mut host, dev) = endpoint(false, 10, Quirks::NONE);
    let timing = host.isoch_timing(dev, 2).unwrap();
    assert!(!timing.contiguous);
    assert_eq!(timing.window.threshold(), 16);
    let mut out = s.alloc(2048, 64);
    out.zero(0, 2048);
    out.sync_for_device(0, 2048);
    let first = packet(out.bus_addr(), 64, 0);
    let next = packet(out.bus_addr_at(100), 64, 1);
    let miss = Err(TransferError::Host(
        CompletionCode::MissedServiceError.raw(),
    ));
    let before = doorbells(&s, dev);
    for start in [
        timing.window.current(),
        timing.window.first().wrapping_sub(1),
        timing.window.last() + 1,
    ] {
        assert_eq!(
            host.submit_isoch(&s, dev, first, IsochStart::Frame(start)),
            miss
        );
    }
    assert_eq!(
        host.submit_isoch_batch(
            &s,
            dev,
            &[first; 9],
            IsochStart::Frame(timing.window.last())
        ),
        miss
    );
    for bad in [
        packet(next.data.addr, 1025, 1),
        Transfer {
            endpoint: 0x82,
            ..next
        },
    ] {
        assert_eq!(
            host.submit_isoch_batch(&s, dev, &[first, bad], IsochStart::Asap),
            Err(TransferError::Unsupported)
        );
    }
    assert_eq!(doorbells(&s, dev), before);
    let start = IsochStart::Frame(timing.window.recommended(timing.interval).unwrap());
    host.submit_isoch_batch(&s, dev, &[first, next], start)
        .unwrap();
    assert_eq!(
        host.submit_isoch(&s, dev, first, start),
        Err(TransferError::Busy)
    );
    s.tick();
    s.advance(ms(10));
    host.poll(&s);
    for token in [0, 1] {
        let done = host.take_completion(dev, 2).unwrap();
        assert_eq!((done.token, done.status), (token, Ok(())));
    }
    assert_eq!(doorbells(&s, dev), before + 1);
    audit(&s, &host);
}

#[test]
fn split_dma_is_one_packet_and_failure_keeps_the_tail_owned() {
    let (s, mut host, dev) = endpoint(true, 0, Quirks::NONE);
    let mut out = s.alloc(0x10200, 0x10000);
    let expected = pattern(512, 0x5a);
    out.write_bytes(0xff00, &expected);
    out.sync_for_device(0xff00, 512);
    let a = packet(out.bus_addr_at(0xff00), 512, 5);
    s.with_device(|m, _| m.inject(Fault::IsochTransactionError));
    host.submit_isoch(&s, dev, a, IsochStart::Asap).unwrap();
    s.tick();
    s.advance(us(60));
    assert!(s.irq_asserted());
    host.poll(&s);
    assert_eq!(host.take_completion(dev, 2), None);
    assert_eq!(
        s.run(host.configure_endpoints(&s, dev, &[], ms(5))),
        Err(TransferError::Busy)
    );
    s.advance(us(60));
    host.poll(&s);
    let c = host.take_completion(dev, 2).unwrap();
    assert_eq!(
        (c.token, c.status, c.transferred),
        (5, Err(TransferError::TransactionError), 0)
    );
    assert_eq!(host.take_completion(dev, 2), None);
    host.submit_isoch(&s, dev, a, IsochStart::Asap).unwrap();
    s.tick();
    s.advance(ms(1));
    host.poll(&s);
    assert_eq!(host.take_completion(dev, 2).unwrap().transferred, 512);
    let input = s.alloc(0x10400, 0x10000);
    let r = Transfer {
        endpoint: 0x82,
        ..packet(input.bus_addr_at(0xff80), 1024, 6)
    };
    host.submit_isoch(&s, dev, r, IsochStart::Asap).unwrap();
    s.tick();
    s.advance(ms(1));
    host.poll(&s);
    let c = host.take_completion(dev, 0x82).unwrap();
    assert_eq!((c.token, c.transferred, c.status), (6, 512, Ok(())));
    let mut actual = [0; 512];
    input.sync_for_cpu(0xff80, 512);
    input.read_bytes(0xff80, &mut actual);
    assert_eq!(&actual[..], &expected);
    audit(&s, &host);
}

#[test]
fn stop_and_cancel_before_the_first_frame() {
    let (s, mut host, dev) = endpoint(true, 0, Quirks::NONE);
    let mut out = s.alloc(64, 64);
    out.zero(0, 64);
    out.sync_for_device(0, 64);
    let a = packet(out.bus_addr(), 64, 1);
    let start = IsochStart::Frame(host.frame_number().unwrap() + 50);
    host.submit_isoch_batch(&s, dev, &[a, Transfer { token: 2, ..a }], start)
        .unwrap();
    s.tick();
    s.advance(ms(1));
    assert_eq!(host.poll(&s), Polled::Idle);
    s.run(host.cancel(&s, dev, 2, ms(10))).unwrap();
    host.submit_isoch(&s, dev, Transfer { token: 3, ..a }, IsochStart::Asap)
        .unwrap();
    s.tick();
    s.advance(ms(2));
    host.poll(&s);
    assert_eq!(host.take_completion(dev, 2).unwrap().token, 3);
    s.advance(ms(60));
    assert_eq!(host.poll(&s), Polled::Idle);
    assert_eq!(host.take_completion(dev, 2), None);
    s.with_device(|m, _| assert_eq!(m.device_mut(1).unwrap().isoch_loopback.len(), 64));
    audit(&s, &host);
}

#[test]
fn fatal_and_removed_irq_paths_freeze_submission() {
    for irq in [Irq::ControllerError, Irq::Gone] {
        let (s, mut host, dev) = endpoint(true, 0, Quirks::NONE);
        assert_eq!(host.on_irq(&s, irq), Polled::Idle);
        assert!(host.requires_reset());
        let expected = if irq == Irq::Gone {
            TransferError::ControllerGone
        } else {
            TransferError::Busy
        };
        assert_eq!(host.isoch_timing(dev, 2), Err(expected));
        assert_eq!(
            host.submit_isoch(&s, dev, packet(BusAddr(0), 0, 5), IsochStart::Asap),
            Err(expected)
        );
        assert_eq!(host.frame_number(), None);
        assert_eq!(host.poll(&s), Polled::Idle);
        audit(&s, &host);
    }
}

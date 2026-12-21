//! Secure context handoff, byte-count ABI and cancellation at every await.
use core::{pin::pin, time::Duration};
use hw::{BusAddr, DmaBuffer, Kind, NopHal, dma::HostDma, exec::step};
use scm::{
    Error, Fault, Invalid,
    display::{
        Device, Phase,
        Purpose::{Camera, Ui},
        Switch,
    },
    memory::{CP_CAMERA_PREVIEW, CP_PIXEL, CP_SEC_DISPLAY},
};
use scm_model::{
    display::{Bank, Monitor},
    endpoint::Failure,
};
use sim::{FlatRegs, Sim};

fn host() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(16), BusAddr(0x1_1234_5000))
}

#[test]
fn sid_list_uses_physical_address_and_exact_payload() {
    let s = host();
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    let mut d = s.alloc(4096, 4096);
    d.write_u32_le(12, 0xaaaa_aaaa);
    d.sync_for_device(12, 4);
    let ids = [0x1020_3040, 0, u32::MAX];
    let mut route = Switch::display(d, &ids).unwrap();
    assert_eq!(route.device(), Device::Display);
    assert_eq!(route.streams(), ids);
    s.run(route.enter(&s, &mut mon, &mut bank, Ui)).unwrap();
    assert_eq!(route.phase(), Phase::Active(Ui));
    assert!(bank.detached);
    assert_eq!(mon.firmware.vmid, CP_SEC_DISPLAY);
    assert_eq!(mon.calls[0].command.id(), 0x0200_0c18);
    assert_eq!(&mon.calls[0].words()[..4], &[26, 0x1_1234_5000, 12, 0x11]);
    assert_eq!(mon.firmware.requests[0].streams, ids);
    s.run(route.enter(&s, &mut mon, &mut bank, Ui)).unwrap();
    assert_eq!(
        s.run(route.enter(&s, &mut mon, &mut bank, Camera)),
        Err(Error::Invalid(Invalid::Transition))
    );
    assert_eq!(mon.calls.len(), 1);
    let mut route = route.into_buffer().err().unwrap();
    // Firmware may change the RW list. The return request repacks every SID.
    mon.with_bus(|_, b| b.write_u32_le(BusAddr(0x1_1234_5000), 55));
    s.run(route.release(&s, &mut mon, &mut bank)).unwrap();
    s.run(route.release(&s, &mut mon, &mut bank)).unwrap();
    assert_eq!(route.phase(), Phase::Attached);
    assert_eq!(bank.changes, [false, true]);
    assert_eq!(mon.calls.len(), 2);
    assert_eq!(mon.firmware.vmid, CP_PIXEL);
    assert_eq!(mon.firmware.requests[1].streams, ids);
    assert_eq!(probe::audit::sync(&s.records(), &[]).next(), None);
    assert_eq!(
        route.into_buffer().ok().unwrap().read_u32_le(12),
        0xaaaa_aaaa
    );
}

#[test]
fn rejected_entry_restores_context_and_rotator_denies_ui() {
    let s = host();
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    let mut route = Switch::rotator(s.alloc(4, 4), 0x9955).unwrap();
    assert_eq!(
        s.run(route.enter(&s, &mut mon, &mut bank, Ui)),
        Err(Error::Invalid(Invalid::Transition))
    );
    assert_eq!(bank.changes.len(), 0);
    mon.firmware.status = 41;
    assert_eq!(
        s.run(route.enter(&s, &mut mon, &mut bank, Camera)),
        Err(Error::Device(Fault::Service(41)))
    );
    assert_eq!(bank.changes, [false, true]);
    assert_eq!(route.phase(), Phase::Attached);
    assert_eq!(mon.firmware.vmid, CP_PIXEL);
    assert_eq!(&mon.calls[0].words()[..4], &[21, 0x1_1234_5000, 4, 0x1d]);
    assert_eq!(mon.firmware.requests[0].streams, [0x9955]);
}

#[test]
fn lost_reply_and_denied_return_keep_the_bank_detached() {
    let s = host();
    let mut mon = Monitor::endpoint(&s);
    let mut bank = Bank::default();
    let mut route = Switch::rotator(s.alloc(4, 4), 5).unwrap();
    mon.failures.push_back(Failure::Lost(Kind::Gone));
    assert_eq!(
        s.run(route.enter(&s, &mut mon, &mut bank, Camera)),
        Err(Error::Gone)
    );
    assert_eq!(mon.firmware.vmid, CP_CAMERA_PREVIEW);
    assert_eq!(route.phase(), Phase::Switching(Camera));
    assert_eq!(
        s.run(route.enter(&s, &mut mon, &mut bank, Camera)),
        Err(Error::Invalid(Invalid::Transition))
    );
    mon.firmware.status = 8;
    assert_eq!(
        s.run(route.release(&s, &mut mon, &mut bank)),
        Err(Error::Device(Fault::Service(8)))
    );
    assert_eq!(route.phase(), Phase::Returning(Camera));
    assert!(bank.detached);
    mon.failures.push_back(Failure::Lost(Kind::Timeout));
    assert_eq!(
        s.run(route.release(&s, &mut mon, &mut bank)),
        Err(Error::Device(Fault::Transport(Kind::Timeout)))
    );
    assert_eq!(mon.firmware.vmid, CP_PIXEL);
    assert!(bank.detached);
    bank.failure = Some(Kind::Device);
    assert_eq!(
        s.run(route.release(&s, &mut mon, &mut bank)),
        Err(Error::Device(Fault::Context(Kind::Device)))
    );
    assert_eq!(route.phase(), Phase::Attaching(Camera));
    assert!(bank.detached);
    s.run(route.release(&s, &mut mon, &mut bank)).unwrap();
    assert!(!bank.detached);
    assert_eq!(mon.calls.len(), 4);
    assert_eq!(bank.changes, [false, true, true]);
}

#[test]
fn cancelled_before_and_after_stream_changes() {
    const DELAY: Duration = Duration::from_millis(1);
    for boundary in 0..4 {
        let s = host();
        let mut mon = Monitor::endpoint(&s);
        let mut bank = Bank::default();
        let mut route = Switch::display(s.alloc(4, 4), &[0]).unwrap();
        if boundary > 1 {
            s.run(route.enter(&s, &mut mon, &mut bank, Camera)).unwrap();
        }
        if matches!(boundary, 0 | 3) {
            bank.delay = DELAY;
        } else {
            mon.delay = DELAY;
        }
        if boundary < 2 {
            assert!(step(pin!(route.enter(&s, &mut mon, &mut bank, Camera))).is_pending());
        } else {
            assert!(step(pin!(route.release(&s, &mut mon, &mut bank))).is_pending());
        }
        assert_eq!(
            route.phase(),
            [
                Phase::Detaching(Camera),
                Phase::Switching(Camera),
                Phase::Returning(Camera),
                Phase::Attaching(Camera)
            ][boundary]
        );
        s.run(route.release(&s, &mut mon, &mut bank)).unwrap();
        assert_eq!(route.phase(), Phase::Attached);
        assert_eq!(mon.firmware.vmid, CP_PIXEL);
        assert_eq!(mon.firmware.requests.len(), [0, 1, 2, 2][boundary]);
        assert!(!bank.detached);
        assert_eq!(probe::audit::sync(&s.records(), &[]).next(), None);
    }
}

#[test]
fn descriptor_validation_and_send() {
    let d = || HostDma::new([0; 48], BusAddr(4));
    for bad in [&[][..], &[0; 13]] {
        assert_eq!(
            Switch::display(d(), bad).err(),
            Some(Error::Invalid(Invalid::Streams))
        );
    }
    for addr in [3, u64::MAX - 3] {
        assert_eq!(
            Switch::rotator(HostDma::new([0; 4], BusAddr(addr)), 0).err(),
            Some(Error::Invalid(Invalid::Scratch))
        );
    }
    assert!(Switch::display(HostDma::new([0; 7], BusAddr(4)), &[0, 1]).is_err());
    let mut route = Switch::display(d(), &[0; 12]).unwrap();
    let mut model = scm_model::Model::default();
    let mut bank = Bank::default();
    hw::testing::assert_send(&route.enter(&NopHal, &mut model, &mut bank, Ui));
    hw::testing::assert_send(&route.release(&NopHal, &mut model, &mut bank));
}

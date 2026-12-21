//! USB bus model as a pluggable xHC peer.
#![cfg(feature = "classes")]

use usb::{SetupPacket, Speed};
use usb_model::audio::Uac1Speaker;
use xhci_model::{BulkResult, ControlResult, DeviceSpeed, VirtualDevice};

fn setup(request_type: u8, request: u8, value: u16, index: u16, length: u16) -> [u8; 8] {
    SetupPacket {
        request_type,
        request,
        value,
        index,
        length,
    }
    .to_bytes()
}

#[test]
fn configuration_and_bus_reset() {
    let speaker = Uac1Speaker::device();
    let raw = speaker.config_descriptor();
    let mut device = VirtualDevice::with_function(speaker);
    assert_eq!(device.speed, DeviceSpeed::Full);
    assert_eq!(device.config_descriptor(), raw);
    assert_eq!(
        device.control(setup(0x80, 6, 0x200, 0, 9), &[]),
        ControlResult::Ok(raw[..9].to_vec())
    );
    assert_eq!(device.bulk_out(1, &[1]), BulkResult::Stall);
    assert_eq!(
        device.control(setup(0, 5, 7, 0, 0), &[]),
        ControlResult::Ok(vec![])
    );
    assert_eq!(
        device.control(setup(0, 9, 1, 0, 0), &[]),
        ControlResult::Ok(vec![])
    );
    assert_eq!((device.address, device.configuration), (7, 1));
    assert_eq!(
        device.control(setup(1, 11, 2, 1, 0), &[]),
        ControlResult::Stall
    );
    assert_eq!(
        device.control(setup(1, 11, 1, 1, 0), &[]),
        ControlResult::Ok(vec![])
    );
    assert_eq!(
        device.bulk_out_stream(1, 0, &[1, 2, 3, 4]),
        BulkResult::Ok(vec![])
    );
    let mut cloned = device.clone();
    device.reset();
    let d = device.function_mut().unwrap();
    assert_eq!((d.address, d.configuration), (0, 0));
    assert_eq!(d.class_mut::<Uac1Speaker>().unwrap().alt, 0);
    let copy = cloned
        .function_mut()
        .unwrap()
        .class_mut::<Uac1Speaker>()
        .unwrap();
    assert_eq!(copy.alt, 1);
    assert_eq!(copy.received[0].data, &[1, 2, 3, 4]);
}
#[test]
fn empty_overflow_and_fault() {
    let mut device = VirtualDevice::with_function(usb_model::VirtualDevice::keyboard(Speed::Low));
    let configure = setup(0, 9, 1, 0, 0);
    device.faults.stall_next_control = true;
    assert_eq!(device.control(configure, &[]), ControlResult::Stall);
    assert_eq!(device.configuration, 0);
    assert_eq!(device.control(configure, &[]), ControlResult::Ok(vec![]));
    let keyboard = device.function_mut().unwrap();
    keyboard.faults.transaction_error_next = true;
    keyboard.as_hid_mut().unwrap().reports.push_back(vec![0; 8]);
    assert_eq!(device.bulk_in(0x81, 4), BulkResult::TransactionError);
    assert_eq!(device.bulk_in(0x81, 4), BulkResult::Babble);
    assert_eq!(device.bulk_in(0x81, 8), BulkResult::Nak);
}

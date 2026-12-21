//! Device Management Service wire vectors.
use proptest::prelude::*;
use qmi::{
    Builder, Error, Header, Message, ServiceError, Status,
    dms::{self, Device, MacAddress},
};

#[test]
fn bluetooth_and_wireless_selectors() {
    let mut raw = [0; dms::MAX_MESSAGE];
    let n = Device::Bluetooth.write(&mut raw, 42).unwrap();
    assert_eq!(&raw[..n], &[0, 42, 0, 0x5c, 0, 7, 0, 1, 4, 0, 1, 0, 0, 0]);
    assert_eq!(
        Device::parse(Message::parse(&raw[..n]).unwrap()),
        Ok(Device::Bluetooth)
    );
    raw[10] = 2;
    assert_eq!(
        Device::parse(Message::parse(&raw[..n]).unwrap()),
        Err(ServiceError::Value(1))
    );
    Device::Wlan.write(&mut raw, 42).unwrap();
    assert_eq!(
        Device::parse(Message::parse(&raw[..n]).unwrap()),
        Ok(Device::Wlan)
    );
}
#[test]
fn provisioned_address_and_service_failures() {
    let mut raw = [0; dms::MAX_MESSAGE];
    let mut mac = MacAddress {
        status: Status::OK,
        address: Some(&[2, 3, 4, 5, 6, 7]),
    };
    let n = mac.write(&mut raw, 100).unwrap();
    assert_eq!(
        &raw[..n],
        &[
            2, 100, 0, 0x5c, 0, 17, 0, 2, 4, 0, 0, 0, 0, 0, 0x10, 7, 0, 6, 2, 3, 4, 5, 6, 7
        ]
    );
    let decoded = MacAddress::parse(Message::parse(&raw[..n]).unwrap()).unwrap();
    assert_eq!(decoded.mac(), Some([2, 3, 4, 5, 6, 7]));
    mac.status = Status::failure(dms::NOT_PROVISIONED);
    assert_eq!(mac.mac(), None);
    mac.address = None;
    let n = mac.write(&mut raw, 100).unwrap();
    assert_eq!(
        MacAddress::parse(Message::parse(&raw[..n]).unwrap()),
        Ok(mac)
    );
}
#[test]
fn invalid_count_and_wrong_service_message() {
    let mut raw = [0; 32];
    for (value, error) in [
        (&[8, 6][..], ServiceError::Wire(Error::Width(0x10))),
        (&[9; 10][..], ServiceError::Value(0x10)),
    ] {
        let mut w = Builder::new(
            &mut raw,
            Header::request(3, dms::GET_MAC_ADDRESS).response(),
        )
        .unwrap();
        w.status(Status::OK).unwrap();
        w.bytes(0x10, value).unwrap();
        let n = w.finish().unwrap();
        assert_eq!(
            MacAddress::parse(Message::parse(&raw[..n]).unwrap()),
            Err(error)
        );
        raw[3] = 0;
        assert!(matches!(
            MacAddress::parse(Message::parse(&raw[..n]).unwrap()),
            Err(ServiceError::Unexpected(_))
        ));
    }
}
proptest! {
    #[test]
    fn counted_address(length in 0usize..=10, address in any::<[u8;10]>(), tx in any::<u16>()) {
        let mut out = [0;dms::MAX_MESSAGE];
        let mac=MacAddress{status:Status::OK,address:Some(&address[..length])};
        match mac.write(&mut out,tx) {
            Ok(n) => {
                let msg = Message::parse(&out[..n]).unwrap();
                prop_assert_eq!(msg.header.transaction,tx);
                prop_assert_eq!(MacAddress::parse(msg),Ok(mac));
                prop_assert_eq!(mac.mac().is_some(),length==6);
            }
            Err(e) => {prop_assert!(length>8); prop_assert_eq!(e,ServiceError::Value(0x10));}
        }
    }
}

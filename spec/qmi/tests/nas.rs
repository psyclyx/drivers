//! Network registration, scan, signal and cell data.
use proptest::prelude::*;
use qmi::{
    Builder, Header, Message, Status,
    nas::{self, Plmn, cell, operator, selection, signal, system},
    packed::Sequence,
    radio::{Method, Notice, Octets, Reply, Wide},
};
const PLMN: Plmn = Plmn { mcc: 901, mnc: 12 };
#[test]
fn manual_registration_fields() {
    let input = selection::Registration {
        action: selection::MANUAL,
        target: Some(selection::Target {
            plmn: PLMN,
            radio: nas::LTE,
        }),
        duration: Some(0),
        three: Some(true),
    };
    let mut b = [0; 48];
    let n = nas::RegisterNetwork.write(&mut b, 22, input).unwrap();
    assert_eq!(
        &b[7..n],
        &[
            1, 1, 0, 2, 16, 5, 0, 0x85, 3, 12, 0, 8, 17, 1, 0, 0, 18, 1, 0, 1
        ]
    );
    let view = nas::RegisterNetwork
        .request(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(view.target, input.target);
    assert_eq!(view.three, Some(true));
}
#[test]
fn serving_query_and_update_tag_maps() {
    let mut b = [0; 90];
    for response in [true, false] {
        let h = if response {
            Header::request(3, 0x24).response()
        } else {
            Header::indication(0x24)
        };
        let shift = u8::from(!response);
        let mut builder = Builder::new(&mut b, h).unwrap();
        if response {
            builder.status(Status::OK).unwrap();
        }
        builder.bytes(1, &[1, 1, 1, 2, 2, 8, 12]).unwrap();
        builder.u16(0x1c + shift, 0x7777).unwrap();
        builder.u32(0x1d + shift, 0xaabb_ccdd).unwrap();
        builder.u16(0x24 + shift, 0x1234).unwrap();
        let n = builder.finish().unwrap();
        let msg = Message::parse(&b[..n]).unwrap();
        let (state, lac, cell, tac) = if response {
            let Reply::Success(view) = nas::GetServing.reply(msg).unwrap() else {
                panic!()
            };
            (view.status, view.lac, view.cell, view.tac)
        } else {
            let view = nas::ServingChanged.read(msg).unwrap();
            (view.status, view.lac, view.cell, view.tac)
        };
        assert_eq!(state.registration, nas::REGISTERED);
        assert_eq!(state.ps, nas::ATTACHED);
        assert!(state.radios.iter().eq([nas::LTE, nas::NR]));
        assert_eq!(lac, Some(0x7777));
        assert_eq!(cell, Some(0xaabb_ccdd));
        assert_eq!(tac, Some(0x1234));
    }
}
#[test]
fn technology_preferences_and_nsa_masks() {
    let mut nr = [0u8; 64];
    nr[9] = 1 << 5;
    nr[63] = 0x80;
    let value = selection::Set {
        modes: Some(0x50),
        priority: Some(Sequence::new(&[12, 8])),
        anchored: Some(nr),
        ..Default::default()
    };
    let mut b = [0; 130];
    let n = nas::SetSelection.write(&mut b, 1, value).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(0x30).unwrap(), nr);
    let request = nas::SetSelection.request(msg).unwrap();
    assert!(request.priority.unwrap().iter().eq([12, 8]));
    assert!(selection::contains(&nr, 78));
    assert!(!selection::contains(&nr, 79));
    assert!(!selection::contains(&nr, 0));
    assert!(selection::contains(&nr, 512));
    assert!(!selection::contains(&nr, 513));
}
#[test]
fn scan_validates_variable_description_and_count() {
    let networks = [selection::Found {
        plmn: PLMN,
        status: 1,
        radio: nas::NR,
        three: false,
        name: Octets(b"test"),
    }];
    let entries = Wide(Sequence::new(&networks));
    let mut b = [0; 70];
    let n = nas::ScanResult
        .write(
            &mut b,
            5,
            selection::Results {
                status: selection::PARTIAL,
                entries: Some(entries),
            },
        )
        .unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(&msg.bytes(16).unwrap()[..2], &[1, 0]);
    let view = nas::ScanResult.read(msg).unwrap();
    assert_eq!(
        view.entries.unwrap().0.iter().next().unwrap().name.0,
        b"test"
    );
    b[n - 5] = 5;
    assert!(
        nas::ScanResult
            .read(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
    b[n - 5] = 4;
    b[18] = 1;
    assert!(
        nas::ScanResult
            .read(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn lte_and_nr_signed_signal_values() {
    let mut b = [0; 60];
    let mut builder = Builder::new(&mut b, Header::indication(0x51)).unwrap();
    builder
        .bytes(0x14, &[0xba, 0xf6, 0x9c, 0xff, 0x7b, 0])
        .unwrap();
    builder.bytes(0x17, &[0x90, 0xff, 0xf6, 0xff]).unwrap();
    builder.i16(0x18, -14).unwrap();
    let n = builder.finish().unwrap();
    let view = nas::SignalChanged
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(
        view.lte,
        Some(signal::Lte {
            rssi: -70,
            rsrq: -10,
            rsrp: -100,
            snr: 123
        })
    );
    assert_eq!(
        view.nr,
        Some(signal::Nr {
            rsrp: -112,
            snr: -10
        })
    );
    assert_eq!(view.nr_rsrq, Some(-14));
}
#[test]
fn service_validity_gates_and_nr_indication_tags() {
    let mut b = [0; 90];
    let mut builder = Builder::new(&mut b, Header::indication(0x4e)).unwrap();
    builder.bytes(0x4c, &[2, 2, 1]).unwrap();
    builder
        .bytes(
            0x4d,
            &[
                1, 2, 1, 3, 0, 5, 1, 0, 0, 0, 0, 1, 1, 2, 3, 4, 0, 0, 0, 1, b'9', b'0', b'1', b'1',
                b'2', 0xff, 1, 0xab, 0xcd,
            ],
        )
        .unwrap();
    builder.bytes(0x52, &[1, 2, 3]).unwrap();
    let n = builder.finish().unwrap();
    let view = nas::SystemChanged
        .read(Message::parse(&b[..n]).unwrap())
        .unwrap();
    assert_eq!(view.nr.unwrap().status, 2);
    assert_eq!(view.tac_nr, Some([1, 2, 3]));
    let info = view.nr_info.unwrap();
    assert_eq!(info.tac.get(), Some(0xcdab));
    let reg = info.registration;
    assert_eq!(reg.service.roaming.get(), None);
    assert_eq!(reg.cell.get(), Some(0x0403_0201));
    assert_eq!(reg.identity.get().unwrap().digits().unwrap().plmn, PLMN);
    let mut reply = [0; 120];
    let out = system::Info {
        nr: view.nr,
        nr_info: view.nr_info,
        tac_nr: view.tac_nr,
        ..Default::default()
    };
    let n = nas::GetSystem
        .success(&mut reply, Header::request(2, 0x4d), out)
        .unwrap();
    let m = Message::parse(&reply[..n]).unwrap();
    assert_eq!(m.bytes(0x4b).unwrap().len(), 29);
    assert_eq!(m.bytes(0x50).unwrap(), &[1, 2, 3]);
    assert_eq!(m.get(0x52).unwrap(), None);
}
#[test]
fn nested_cell_measurements_are_bounded() {
    let cells = [cell::Lte {
        physical: 77,
        rsrq: -90,
        rsrp: -800,
        rssi: -700,
        selection: 12,
    }];
    let carriers = [cell::Carrier {
        channel: 42,
        low: 3,
        high: 8,
        priority: 1,
        cells: Sequence::new(&cells),
    }];
    let info = cell::Inter {
        idle: true,
        carriers: Sequence::new(&carriers),
    };
    let mut b = [0; 80];
    let n = nas::GetCells
        .success(
            &mut b,
            Header::request(3, 0x43),
            cell::Location {
                inter: Some(info),
                ..Default::default()
            },
        )
        .unwrap();
    let Reply::Success(view) = nas::GetCells
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    assert!(
        view.inter
            .unwrap()
            .carriers
            .iter()
            .next()
            .unwrap()
            .cells
            .iter()
            .eq(cells)
    );
    b[n - 11] = 2;
    assert!(
        nas::GetCells
            .reply(Message::parse(&b[..n]).unwrap())
            .is_err()
    );
}
#[test]
fn operator_encoding_preserves_code_units() {
    let names = [operator::Localized {
        long: Sequence::new(&[0x0410, 0x0411]),
        short: Sequence::new(&[0x0410]),
        language: 2,
    }];
    let out = operator::Response {
        languages: Some(Sequence::new(&names)),
        ..Default::default()
    };
    let mut b = [0; 64];
    let n = nas::GetName
        .success(&mut b, Header::request(1, 0x44), out)
        .unwrap();
    let Reply::Success(view) = nas::GetName
        .reply(Message::parse(&b[..n]).unwrap())
        .unwrap()
    else {
        panic!()
    };
    let entry = view.languages.unwrap().iter().next().unwrap();
    assert!(entry.long.iter().eq([0x0410, 0x0411]));
    assert_eq!(entry.language, 2);
}
#[test]
fn signal_delta_and_threshold_intervals() {
    let input = signal::ThresholdsV2 {
        lte_rsrp: Some(Sequence::new(&[-1000, -850])),
        nr_snr_delta: Some(5),
        nr_rsrq_delta: Some(8),
        ..Default::default()
    };
    let mut b = [0; 60];
    let n = nas::SetSignalV2.write(&mut b, 1, input).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.u16(0x34), Ok(5));
    assert_eq!(msg.u16(0x39), Ok(8));
    assert!(
        nas::SetSignalV2
            .request(msg)
            .unwrap()
            .lte_rsrp
            .unwrap()
            .iter()
            .eq([-1000, -850])
    );
}
proptest! {
    #[test]
    fn network_digits(mcc in 0u16..=999,mnc in 0u16..=999,three in any::<bool>()){
        let mnc=if three{mnc}else{mnc%100};
        let country=format!("{mcc:03}").into_bytes();
        let mut network=if three{format!("{mnc:03}")}else{format!("{mnc:02}")}.into_bytes();
        network.resize(3,0xff);
        let view=system::Identity{mcc:country.try_into().unwrap(),mnc:network.try_into().unwrap()};
        let decoded=view.digits().unwrap();
        prop_assert_eq!(decoded.plmn.mcc,mcc);
        prop_assert_eq!(decoded.plmn.mnc,mnc);
        prop_assert_eq!(decoded.three,three);
    }
    #[test]
    fn extended_band_number(mask in any::<u64>(),number in 0u16..100){
        let enabled=number>0&&number<=64&&mask&(1<<(number-1))!=0;
        prop_assert_eq!(selection::contains(&mask.to_le_bytes(),number),enabled);
    }
}

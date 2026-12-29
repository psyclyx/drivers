//! Bounded codec invariants.
use crate::{Builder, Error, HEADER, Header, Message, Status, Transactions};

#[kani::proof]
fn header_bounds() {
    let mut bytes = [0xa5; 32];
    let size: usize = kani::any();
    let h = Header::request(kani::any(), kani::any());
    if let Ok(n) = h.write(&mut bytes, size) {
        assert_eq!(n, HEADER + size);
        assert!(n <= bytes.len());
        assert_eq!(Header::parse(&bytes), Ok((h, size)));
    } else {
        assert!(size > bytes.len() - HEADER);
        assert_eq!(bytes, [0xa5; 32]);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn response_roundtrip() {
    let mut b = [0; 14];
    let request = Header::request(kani::any(), kani::any());
    let status = Status {
        result: kani::any(),
        error: kani::any(),
    };
    let mut w = Builder::new(&mut b, request.response()).unwrap();
    w.status(status).unwrap();
    let n = w.finish().unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.status(), Ok(status));
    assert!(msg.header.matches(request));
    let mut other = request;
    other.transaction ^= 1;
    assert!(!msg.header.matches(other));
}
#[kani::proof]
#[kani::unwind(7)]
fn hostile_message() {
    let bytes: [u8; 20] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= bytes.len());
    if let Ok(msg) = Message::parse(&bytes[..n]) {
        let mut total = HEADER;
        for tlv in msg.tlvs() {
            total += 3 + tlv.unwrap().value.len();
        }
        assert_eq!(total, n);
    }
}
#[kani::proof]
fn transactions_wrap() {
    let mut ids = Transactions { last: kani::any() };
    let prev = ids.last();
    let next = ids.request(kani::any());
    assert!(next.transaction != 0 && next.transaction != prev);
    assert_eq!(next.transaction, ids.last());
}
#[kani::proof]
fn rejected_append_is_atomic() {
    let mut bytes = [0x11; HEADER + 4];
    let mut w = Builder::new(&mut bytes, Header::indication(3)).unwrap();
    let n: usize = kani::any();
    kani::assume(n > 1);
    let err = w.reserve(9, n).unwrap_err();
    assert!(matches!(err, Error::Space | Error::Length));
    assert_eq!(w.size(), HEADER);
    assert_eq!(bytes, [0x11; HEADER + 4]);
}
#[kani::proof]
#[kani::unwind(3)]
fn dms_address_round_trip() {
    use crate::dms::{GET_MAC_ADDRESS, MAX_MESSAGE, MacAddress};
    let tx = kani::any();
    let address: [u8; 6] = kani::any();
    let mut out = [0; MAX_MESSAGE];
    let reply = MacAddress {
        status: Status::OK,
        address: Some(&address),
    };
    let n = reply.write(&mut out, tx).unwrap();
    let msg = Message::parse(&out[..n]).unwrap();
    assert!(msg.header.matches(Header::request(tx, GET_MAC_ADDRESS)));
    let mac = MacAddress::parse(msg).unwrap().mac().unwrap();
    // Every byte, without the loop of an array comparison.
    let i: usize = kani::any();
    kani::assume(i < mac.len());
    assert_eq!(mac[i], address[i]);
}

#[kani::proof]
#[kani::unwind(3)]
fn wlfw_msa_assignment() {
    use crate::wlfw::{Region, Regions, id};
    let r = Region {
        address: kani::any(),
        size: kani::any(),
        secure: kani::any(),
    };
    let regions = Regions::new(&[r]).unwrap();
    let mut bytes = [0; 31];
    let mut w = Builder::new(&mut bytes, Header::request(1, id::MSA_INFO).response()).unwrap();
    w.status(Status::OK).unwrap();
    regions.encode(&mut w).unwrap();
    assert_eq!(w.finish().unwrap(), bytes.len());
    let msg = Message::parse(&bytes).unwrap();
    let decoded = Regions::decode(msg).unwrap();
    assert_eq!(decoded.as_slice(), &[r]);
}
#[kani::proof]
fn wlfw_counted_array_bounds() {
    use crate::service::counted;
    let mut bytes = [0; 65];
    let count: u8 = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= bytes.len());
    bytes[0] = count;
    let result = counted(&bytes[..n], 0x11, 12, 20);
    assert_eq!(
        result.is_ok(),
        count <= 12 && n == 1 + usize::from(count) * 20
    );
    if let Ok(rows) = result {
        assert_eq!(rows.len(), usize::from(count) * 20);
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn wlfw_diagnostic_round_trip() {
    use crate::wlfw::{Diagnostic, id};
    let event = Diagnostic {
        offset: kani::any(),
        length: kani::any(),
    };
    let mut bytes = [0; 19];
    let mut w = Builder::new(&mut bytes, Header::indication(id::MSA_READY_IND)).unwrap();
    event.encode(&mut w).unwrap();
    let n = w.finish().unwrap();
    assert_eq!(
        Diagnostic::decode(Message::parse(&bytes[..n]).unwrap()),
        Ok(event)
    );
}

#[kani::proof]
fn ssctl_transition_values() {
    use crate::ssctl::{Driven, Stage};
    let n: u32 = kani::any();
    assert_eq!(Stage::parse(n).is_ok(), n <= 3);
    assert_eq!(Driven::parse(n).is_ok(), n <= 1);
    if let Ok(stage) = Stage::parse(n) {
        assert_eq!(stage as u32, n);
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn ssctl_shutdown_indication_is_not_a_reply() {
    use crate::ssctl;
    let id: u16 = kani::any();
    let request = Header::request(id, ssctl::SHUTDOWN);
    let mut bytes = [0u8; HEADER];
    let n = ssctl::ready(&mut bytes).unwrap();
    let message = Message::parse(&bytes[..n]).unwrap();
    assert!(ssctl::shutdown_ready(message).is_ok());
    assert!(!message.header.matches(request));
}

#[kani::proof]
fn notification_values() {
    use crate::servreg::notify::State;
    let raw: u32 = kani::any();
    let value = State::parse(raw, 1);
    assert_eq!(
        value.is_ok(),
        matches!(raw, 0x0fff_ffff | 0x1fff_ffff | 0x2fff_ffff | 0x7fff_ffff)
    );
    if let Ok(state) = value {
        assert_eq!(state as u32, raw);
    }
}
#[kani::proof]
fn nested_ack_id() {
    use crate::servreg::notify::{ACK, Action, State, Update};
    let id: u16 = kani::any();
    let update = Update {
        name: b"test",
        current: State::Up,
        transaction: id,
    };
    let req = update.acknowledge();
    assert_eq!(req.action, Action::Acknowledge(id));
    assert_eq!(req.action.id(), ACK);
}
#[kani::proof]
fn vote_encoding() {
    let value: u8 = kani::any();
    let decoded = crate::service::boolean(value, 1);
    assert_eq!(decoded.is_ok(), value <= 1);
    if let Ok(v) = decoded {
        assert_eq!(u8::from(v), value);
    }
}

#[kani::proof]
fn temperature_report_reason() {
    let raw: u32 = kani::any();
    let result = crate::thermal::sensor::Cause::parse(raw);
    assert_eq!(result.is_ok(), raw <= 2);
    if let Ok(value) = result {
        assert_eq!(value as u32, raw);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn mitigation_request_level() {
    use crate::thermal::cooling::{Action, Request};
    let raw: u8 = kani::any();
    let req = Request {
        name: b"q",
        action: Action::Set(raw),
    };
    let mut bytes = [0; 16];
    let n = req.write(&mut bytes, 1).unwrap();
    assert_eq!(n, 16);
    assert_eq!(bytes[15], raw);
    let msg = Message::parse(&bytes).unwrap();
    assert_eq!(Request::parse(msg).unwrap(), req);
}
#[kani::proof]
#[kani::unwind(4)]
fn optional_scalar_size() {
    let raw: u8 = kani::any();
    let payload = [16, 1, 0, raw];
    let msg = Message {
        header: Header::request(1, 0),
        payload: &payload,
    };
    assert_eq!(msg.optional_u8(16), Ok(Some(raw)));
    assert!(msg.optional_u16(16).is_err());
    assert_eq!(msg.optional_u16(17), Ok(None));
}

#[kani::proof]
fn heap_alignment() {
    let raw: u32 = kani::any();
    let result = crate::memshare::Alignment::parse(raw);
    assert_eq!(result.is_ok(), raw < 12);
    if let Ok(a) = result {
        assert!(a.bytes().is_power_of_two());
        assert_eq!(a.raw(), raw);
        assert_eq!(crate::memshare::Alignment::new(a.bytes()), Some(a));
    }
}
#[kani::proof]
fn heap_end() {
    let block = crate::memshare::Block {
        address: kani::any(),
        bytes: kani::any(),
    };
    if let Some(end) = block.end() {
        assert!(end > block.address);
        assert_eq!(end - block.address, u64::from(block.bytes));
    } else {
        assert!(block.bytes == 0 || block.address > u64::MAX - u64::from(block.bytes));
    }
}
#[kani::proof]
fn heap_processor() {
    let raw: u32 = kani::any();
    assert_eq!(crate::memshare::Processor::parse(raw, 3).is_ok(), raw <= 2);
}

#[kani::proof]
#[kani::unwind(4)]
fn ipa_load_identity() {
    let mut b = [0; 11];
    let txn: u16 = kani::any();
    let loaded: bool = kani::any();
    let n = crate::ipa::init::loaded(&mut b, txn, loaded).unwrap();
    assert_eq!(n, b.len());
    let msg = Message::parse(&b).unwrap();
    assert_eq!(msg.header, Header::request(txn, crate::ipa::LOADED));
    assert_eq!(crate::ipa::init::load_status(msg), Ok(loaded));
}
#[kani::proof]
#[kani::unwind(5)]
fn ipa_announced_endpoint() {
    use crate::{ipa::control::Endpoint, packed::Record};
    let e = Endpoint {
        interconnect: kani::any(),
        kind: kani::any(),
        id: kani::any(),
        state: kani::any(),
    };
    let mut b = [0; 16];
    e.write(&mut b, 16).unwrap();
    assert_eq!(Endpoint::read(&b, 16), Ok(e));
    assert_eq!(b[8], e.id as u8);
}
#[kani::proof]
#[kani::unwind(5)]
fn ipa_quota_record() {
    use crate::{ipa::stats::Quota, packed::Record};
    let q = Quota {
        mux: kani::any(),
        megabytes: kani::any(),
    };
    let mut b = [0; 12];
    q.write(&mut b, 1).unwrap();
    assert_eq!(Quota::read(&b, 1), Ok(q));
    assert_eq!(b[4], q.megabytes as u8);
}
#[kani::proof]
#[kani::unwind(5)]
fn array_count_width() {
    use crate::packed::Words;
    let b: [u8; 6] = kani::any();
    if let Ok(values) = Words::parse(&b, 16, 256) {
        assert_eq!(b[0], 1);
        assert_eq!(b[1], 0);
        assert_eq!(values.len(), 1);
        assert_eq!(
            values.get(0),
            Some(u32::from_le_bytes([b[2], b[3], b[4], b[5]]))
        );
        assert!(values.get(1).is_none());
    }
    assert!(Words::parse(&b, 16, 255).is_err());
}
#[kani::proof]
#[kani::unwind(6)]
fn ipa_firewall_result() {
    use crate::ipa::filter::FirewallStatus;
    let s = FirewallStatus {
        success: kani::any(),
        mux: kani::any(),
    };
    let mut b = [0; 18];
    let n = s.indicate(&mut b, 1).unwrap();
    assert_eq!(n, b.len());
    assert_eq!(b[10], u8::from(!s.success));
    assert_eq!(FirewallStatus::parse(Message::parse(&b).unwrap()), Ok(s));
}

#[kani::proof]
#[kani::unwind(10)]
fn endpoint_pair() {
    let b: [u8; 8] = kani::any();
    assert_eq!(crate::data::Endpoint::read(b).bytes(), b);
}
#[kani::proof]
fn reader_bounds() {
    let b = [0; 14];
    let mut r = crate::packed::Reader::new(&b, 1);
    let n: usize = kani::any();
    if let Ok(value) = r.take(n) {
        assert_eq!(value.len(), n);
        assert_eq!(r.rest().len() + n, 14);
    } else {
        assert!(n > 14);
        assert_eq!(r.rest().len(), 14);
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn dpm_name() {
    use crate::dpm::Control;
    let mut b = [0; 13];
    b[0] = kani::any();
    if let Ok(v) = crate::packed::read::<Control<'_>>(&b, 0x10) {
        assert_eq!(b[0], 4);
        assert_eq!(v.name.len(), 4);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn dfc_nested_count() {
    let mut b = [0; 18];
    b[9] = kani::any();
    if let Ok(grant) = crate::packed::read::<crate::dfc::Grant<'_>>(&b, 0x10) {
        assert_eq!(grant.qos.len(), 1);
        assert_eq!(b[9], 1);
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn wda_power_mode() {
    let mut b = [0; 11];
    let on: bool = kani::any();
    let req = crate::wda::Request::Enable(on);
    let n = req.write(&mut b, 42).unwrap();
    assert_eq!(n, b.len());
    let msg = Message::parse(&b).unwrap();
    assert_eq!(msg.header.id, crate::wda::ENABLE);
    assert!(matches!(crate::wda::Request::parse(msg),Ok(crate::wda::Request::Enable(x)) if x==on));
}

#[kani::proof]
#[kani::unwind(6)]
fn wds_family() {
    use crate::{radio::Method, wds};
    let mut b = [0; 11];
    let family: u8 = kani::any();
    let n = wds::SetFamily
        .write(&mut b, 12, wds::Family { family })
        .unwrap();
    assert_eq!(n, b.len());
    assert_eq!(b[10], family);
    assert_eq!(
        wds::SetFamily
            .request(Message::parse(&b).unwrap())
            .unwrap()
            .family,
        family
    );
}
#[kani::proof]
#[kani::unwind(10)]
fn qos_flow() {
    use crate::qos::Event;
    let b: [u8; 6] = kani::any();
    let event = crate::packed::read::<Event>(&b, 1).unwrap();
    assert_eq!(event.id, u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
    assert_eq!(event.status, b[4]);
    assert_eq!(event.event, b[5]);
}
#[kani::proof]
#[kani::unwind(8)]
fn dsd_count() {
    let mut b = [0; 12];
    b[0] = kani::any();
    if let Ok(e) = crate::packed::read::<crate::dsd::Entry<'_>>(&b, 1) {
        assert_eq!(e.name.0.len(), 3);
        assert_eq!(b[0], 3);
    }
}
#[kani::proof]
fn radio_capabilities() {
    use crate::radio::{Octets, Supported};
    let v: u8 = kani::any();
    let b = [v];
    let caps = Supported {
        bits: Some(Octets(&b)),
    };
    let n: u16 = kani::any();
    if n >= 8 {
        assert_eq!(caps.supports(n), Some(false))
    } else {
        assert_eq!(caps.supports(n), Some((v >> n) & 1 != 0))
    }
}

#[kani::proof]
fn dms_clock_width() {
    use crate::dms::modem::DeviceTime;
    let ticks: [u8; 6] = kani::any();
    let reading = DeviceTime {
        ticks,
        source: kani::any(),
    };
    assert_eq!(reading.count() >> 48, 0);
    assert_eq!(reading.count() as u8, ticks[0]);
}
#[kani::proof]
fn card_status_order() {
    use crate::uim::Status;
    let word = Status {
        sw1: kani::any(),
        sw2: kani::any(),
    };
    assert_eq!((word.value() >> 8) as u8, word.sw1);
    assert_eq!(word.value() as u8, word.sw2);
}
#[kani::proof]
#[kani::unwind(6)]
fn card_path_size() {
    use crate::uim::file::File;
    let mut buf = [0; 6];
    let n: usize = kani::any();
    kani::assume(n <= 4);
    let path = [1, 2, 3, 4];
    let f = File::new(3, &path[..n], &mut buf);
    assert_eq!(f.is_some(), n <= 3);
    if let Some(f) = f {
        assert_eq!(f.path.0.len(), n * 2);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn apdu_status_suffix() {
    use crate::{radio::Octets, uim::channel::Response};
    let b: [u8; 4] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= b.len());
    let result = Response {
        long: None,
        data: Some(Octets(&b[..n])),
    }
    .split();
    assert_eq!(result.is_some(), n >= 2);
    if let Some((body, word)) = result {
        assert_eq!(body.len() + 2, n);
        assert_eq!(word.sw1, b[n - 2]);
        assert_eq!(word.sw2, b[n - 1]);
    }
}

#[kani::proof]
fn radio_band_index() {
    let b: [u8; 2] = kani::any();
    let index: u16 = kani::any();
    let enabled = crate::nas::selection::contains(&b, index);
    if index == 0 || index > 16 {
        assert!(!enabled);
    } else {
        assert_eq!(enabled, u16::from_le_bytes(b) & (1 << (index - 1)) != 0);
    }
}
#[kani::proof]
#[kani::unwind(6)]
fn network_identity() {
    let m = crate::nas::system::Identity {
        mcc: kani::any(),
        mnc: kani::any(),
    };
    if let Some(d) = m.digits() {
        assert!(d.plmn.mcc < 1000);
        assert!(d.plmn.mnc < if d.three { 1000 } else { 100 });
        assert_eq!(d.three, m.mnc[2] != 0xff);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn signed_reference_power() {
    let b: [u8; 6] = kani::any();
    let v = crate::packed::read::<crate::nas::signal::Lte>(&b, 20).unwrap();
    assert_eq!(v.rsrp, i16::from_le_bytes([b[2], b[3]]));
    assert_eq!(v.snr, i16::from_le_bytes([b[4], b[5]]));
}
#[kani::proof]
#[kani::unwind(3)]
fn neighbor_cell_count() {
    let mut b = [0; 16];
    b[5] = kani::any();
    if let Ok(r) = crate::packed::read::<crate::nas::cell::Carrier<'_>>(&b, 20) {
        assert_eq!(r.cells.len(), 1);
        assert_eq!(b[5], 1);
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn voice_identity() {
    let b: [u8; 7] = kani::any();
    let call = crate::packed::read::<crate::voice::Call>(&b, 1).unwrap();
    assert_eq!(call.id, b[0]);
    assert_eq!(call.state, b[1]);
    assert_eq!(call.line, b[6]);
}
#[kani::proof]
#[kani::unwind(6)]
fn voice_code_units() {
    let mut b = [0; 5];
    b[0] = kani::any();
    if let Ok(words) = crate::packed::read::<crate::packed::Sequence<'_, u16>>(&b, 0x11) {
        assert_eq!(words.len(), 2);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn wms_storage_count() {
    let mut b = [0; 9];
    b[..4].copy_from_slice(&kani::any::<[u8; 4]>());
    if let Ok(entries) = crate::packed::read::<crate::wms::Entries<'_>>(&b, 1) {
        assert_eq!(entries.0.len(), 1);
        assert_eq!(&b[..4], &[1, 0, 0, 0]);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn incoming_ack_identity() {
    let b: [u8; 6] = kani::any();
    let receipt = crate::packed::read::<crate::wms::Receipt>(&b, 1);
    assert_eq!(receipt.is_ok(), b[5] <= 1);
    if let Ok(v) = receipt {
        assert_eq!(v.transaction, u32::from_le_bytes([b[0], b[1], b[2], b[3]]));
        assert_eq!(v.success, b[5] == 1);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn ims_access_points() {
    let mut b = [0; 7];
    b[0] = kani::any();
    if let Ok(entries) = crate::packed::read::<crate::ims::Apns<'_>>(&b, 0x19) {
        assert_eq!(entries.0[0].0.len(), 1);
        assert!(entries.0[5].0.is_empty());
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn pdc_image_frame() {
    let mut b = [0; 13];
    b[9] = kani::any();
    b[10] = kani::any();
    if let Ok(frame) = crate::packed::read::<crate::pdc::Frame<'_>>(&b, 1) {
        assert_eq!(frame.data.0.len(), 2);
        assert_eq!(b[9], 2);
        assert_eq!(b[10], 0);
    }
}
#[kani::proof]
#[kani::unwind(3)]
fn pbm_nested_count() {
    let mut b = [0; 4];
    b[1] = kani::any();
    if let Ok(dir) = crate::packed::read::<crate::pbm::Directory<'_>>(&b, 1) {
        assert_eq!(dir.numbers.len(), 1);
    }
}

#[kani::proof]
#[kani::unwind(9)]
fn gps_week_and_millis() {
    let b = kani::any::<[u8; 6]>();
    let v = crate::packed::read::<crate::loc::fix::GpsTime>(&b, 0x27).unwrap();
    assert_eq!(v.week, u16::from_le_bytes([b[0], b[1]]));
    assert_eq!(v.millis, u32::from_le_bytes([b[2], b[3], b[4], b[5]]));
}
#[kani::proof]
#[kani::unwind(10)]
fn position_injection_count() {
    let mut b = [0; 8];
    b[..4].copy_from_slice(&kani::any::<[u8; 4]>());
    let v = crate::packed::read::<crate::loc::fix::Used<'_>>(&b, 0x26);
    assert_eq!(v.is_ok(), b[..4] == [2, 0, 0, 0]);
}
#[kani::proof]
fn excluded_observation() {
    let raw = kani::any::<u64>();
    let row = crate::loc::gnss::Measurement {
        status: raw,
        ..Default::default()
    };
    assert_eq!(row.excluded(), raw & 0xffc0_0000_0000_0000 != 0);
}
#[kani::proof]
#[kani::unwind(9)]
fn orbit_part_count() {
    let mut b = [0; 5];
    b[0] = kani::any();
    b[1] = kani::any();
    let part = crate::packed::read::<crate::radio::Octets<'_, 1024>>(&b, 4);
    assert_eq!(part.is_ok(), b[0] == 3 && b[1] == 0);
}

#[kani::proof]
fn long_card_response_extent() {
    let size = kani::any::<u16>();
    let offset = kani::any::<u16>();
    let chunk = crate::uim::extended::Part {
        token: 0,
        size,
        offset,
        data: crate::radio::Octets(&[0; 4]),
    };
    let end = usize::from(offset) + 4;
    assert_eq!(chunk.range().is_some(), end <= usize::from(size));
    if let Some(bytes) = chunk.range() {
        assert_eq!(bytes.start, usize::from(offset));
        assert_eq!(bytes.end, end);
    }
}
#[kani::proof]
#[kani::unwind(11)]
fn ip_media_flags() {
    let b = kani::any::<[u8; 9]>();
    let data = crate::packed::read::<crate::voice::extended::Media>(&b, 0x1b).unwrap();
    assert_eq!(data.id, b[0]);
    assert_eq!(data.mask as u8, b[1]);
    assert_eq!(data.mask >> 56, u64::from(b[8]));
}
#[kani::proof]
#[kani::unwind(6)]
fn waiting_message_flag() {
    let b = kani::any::<[u8; 3]>();
    let result = crate::packed::read::<crate::wms::extended::Count>(&b, 1);
    assert_eq!(result.is_ok(), b[1] <= 1);
    if let Ok(entry) = result {
        assert_eq!(entry.count, b[2]);
        assert_eq!(entry.active, b[1] == 1);
    }
}
#[kani::proof]
fn pbm_name_extent() {
    let data = [0u8; 260];
    let n = usize::from(kani::any::<u16>()).min(data.len());
    let result = crate::pbm::records::Name::new(&data[..n]);
    assert_eq!(result.is_some(), n <= 254 && n & 1 == 0);
}

#[kani::proof]
#[kani::unwind(7)]
fn nas_ims_registration() {
    let value = kani::any::<[u8; 5]>();
    let result = crate::packed::read::<crate::nas::subscription::Registration>(&value, 2);
    assert_eq!(result.is_ok(), value[4] <= 1);
    if let Ok(v) = result {
        assert_eq!(
            v.kind,
            u32::from_le_bytes([value[0], value[1], value[2], value[3]])
        );
        assert_eq!(v.registered, value[4] == 1);
    }
}

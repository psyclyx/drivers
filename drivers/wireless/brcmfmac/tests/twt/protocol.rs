//! Command images and hostile response lengths.
use super::*;
use brcmfmac::wire::wl::{Request, code};
use hw::ByteSource;
use proptest::prelude::*;

fn encoded(command: Command) -> Vec<u8> {
    let mut bytes = [0xff; twt::REQUEST_BYTES];
    let request = command.request(&mut bytes).unwrap();
    assert_eq!(
        request.code(),
        if command.response_bytes() == 0 {
            code::SET_VAR
        } else {
            code::GET_VAR
        }
    );
    let mut out = [0x55; 96];
    let n = request.encode(&mut out).unwrap();
    out[..n].to_vec()
}

#[test]
fn commands_preserve_versions_legacy_fields_and_link_selection() {
    let caps = encoded(Command::Capabilities);
    assert_eq!(&caps[..12], b"twt\0\x09\0\x0c\0\x01\0\x08\0");
    assert_eq!(caps[12..], [0; 8]);
    let range = encoded(Command::Range);
    assert_eq!(&range[4..12], &[13, 0, 28, 0, 1, 0, 24, 0]);
    assert_eq!(range.len(), 36);
    let id = Id::new(0x32).unwrap();
    let stats = encoded(Command::Stats {
        session: id,
        clear: true,
    });
    assert_eq!(&stats[4..12], &[5, 0, 24, 0, 1, 0, 20, 0]);
    assert_eq!(&stats[18..24], &[0x32, 0, 1, 0, 255, 255]);
    assert_eq!(stats[24..], [0; 8]);
    let setup = encoded(config(None, None));
    assert_eq!(&setup[4..12], &[11, 0, 60, 0, 0, 0, 56, 0]);
    assert_eq!(setup[25], 255);
    assert_eq!(setup.u32_at(36), 400);
    assert_eq!(setup.u32_at(40), 3000);
    assert_eq!(setup.u32_at(44), 4000);
    assert_eq!(setup.u32_at(48), 2000);
    assert_eq!(setup.u32_at(52), 300);
    assert_eq!(setup.u32_at(56), 500);
    assert_eq!(setup[60..], [255; 8]);
    assert_eq!(encoded(config(None, Some(Link { index: 0, id: 9 }))), setup);
    let update = encoded(config(Some(id), Some(Link { index: 2, id: 12 })));
    assert_eq!(&update[..13], b"link:twt\0\x02\0\0\0");
    assert_eq!(update[34], 0x32);
    let suspend = encoded(Command::Suspend(id));
    assert_eq!(&suspend[4..12], &[3, 0, 44, 0, 0, 0, 40, 0]);
    assert_eq!(&suspend[18..22], &[0x32, 0, 0, 255]);
    assert_eq!(suspend[22..], [0; 30]);
    let resume = encoded(Command::Resume(id));
    assert_eq!(resume[20], 2);
    assert_eq!(resume.u32_at(28), 1000);
    let end = encoded(Command::Teardown(id));
    assert_eq!(&end[4..12], &[2, 0, 18, 0, 0, 0, 14, 0]);
    assert_eq!(&end[18..28], &[0, 255, 255, 0, 0, 0, 0, 0x32, 0, 0]);
    assert!(Id::new(255).is_none());
    assert!(
        config(None, Some(Link { index: 3, id: 0 }))
            .request(&mut [0; 64])
            .is_err()
    );
    assert!(config(None, None).request(&mut [0; 63]).is_err());
    assert!(
        Request::get("x", &[])
            .on_link(255)
            .encode(&mut [0; 20])
            .is_err()
    );
    assert!(
        Request::direct(1, &[])
            .on_link(0)
            .encode(&mut [0; 20])
            .is_err()
    );
}

fn event(data: &[u8]) -> Event<'_> {
    Event {
        kind: Kind::TWT,
        data,
        status: 0,
        flags: 0,
        reason: 0,
        auth: 0,
        interface: 0,
        bss: 0,
        peer: PEER,
        name: b"wlan",
    }
}
#[test]
fn notification_lengths_are_independent_and_failed_negotiations_may_omit_parameters() {
    let mut bytes = vec![0, 0, 16, 0, 1, 0, 0, 0, 0, 0, 8, 0, 4, 2, 255, 255];
    bytes.extend((-17i32).to_le_bytes());
    let e = event(&bytes).twt().unwrap().unwrap();
    assert_eq!(
        (e.reason, e.status, e.session, e.detail),
        (2, -17, None, Detail::SetupFailed)
    );
    for n in 0..bytes.len() {
        assert!(event(&bytes[..n]).twt().is_err());
    }
    for field in [0, 2, 4, 8, 10] {
        let mut bad = bytes.clone();
        bad[field] = 8;
        if field == 10 {
            bad[field] = 12;
        }
        assert!(event(&bad).twt().is_err());
    }
    bytes[16..].fill(0);
    assert!(event(&bytes).twt().is_err());
    let mut ready = [0, 0, 12, 0, 4, 0, 0, 0, 0, 0, 4, 0, 1, 3, 0, 0];
    let e = event(&ready).twt().unwrap().unwrap();
    assert_eq!((e.reason, e.link, e.detail), (0, Some(3), Detail::Allowed));
    ready[13] = 32;
    assert!(event(&ready).twt().is_err());
}

#[test]
fn stats_validate_whole_batch_and_matching_id_before_exposure() {
    let mut bytes = vec![0; 160];
    bytes[..8].copy_from_slice(&[2, 0, 156, 0, 2, 0, 0, 0]);
    for at in [8, 84] {
        bytes[at] = 2;
        bytes[at + 2] = 72;
        bytes[at + 12] = 6;
        bytes[at + 13] = 255;
    }
    let id = Id::new(6).unwrap();
    let stats = Stats::parse(&bytes, id).unwrap();
    assert_eq!(stats.len(), 2);
    for n in 0..bytes.len() {
        assert!(Stats::parse(&bytes[..n], id).is_err());
    }
    for at in [0, 2, 4, 8, 10, 20, 84, 86, 96, 97] {
        let mut bad = bytes.clone();
        bad[at] = 0xf1;
        assert!(Stats::parse(&bad, id).is_err());
    }
}

proptest! {
    #[test]
    fn midpoint_cannot_overflow(a in 1u32..u32::MAX,b in 1u32..u32::MAX){
        let selected=Range{min:a.min(b),max:a.max(b)};
        let v=selected.select(selected).unwrap();
        let sum=u64::from(a)+u64::from(b);
        prop_assert_eq!(u64::from(v)*2, sum&!1);
        prop_assert!((selected.min..=selected.max).contains(&v));
    }
    #[test]
    fn arbitrary_firmware_reports_are_bounded(data in proptest::collection::vec(any::<u8>(),0..700)){
        if let Ok(stats)=Stats::parse(&data,Id::new(0).unwrap()){
            prop_assert!(stats.len()<=twt::SCHEDULES);
            let n=stats.len();
            prop_assert_eq!(stats.count(),n);
        }
        if let Ok(Some(notice))=event(&data).twt(){
            prop_assert!(data.len()>=16);
            prop_assert!(notice.link.is_none_or(|i|i<16));
        }
    }
}

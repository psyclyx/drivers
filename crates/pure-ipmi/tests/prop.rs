//! Property tests: every pure function in `wire` and `regs` against a
//! reference written here from the spec, and whole transactions of any
//! size over KCS and BT against the model.

mod common;

use common::*;
use proptest::prelude::*;
use pure_hw::ArrayMmio;
use pure_ipmi::regs::{KcsStatus, RegLayout, kcs_state};
use pure_ipmi::wire::device_id::bcd;
use pure_ipmi::wire::msg::{EncodeError, netfn_lun, split_netfn_lun};
use pure_ipmi::wire::{
    AdditionalSupport, BtCapabilities, CompletionCode, DeviceId, IPMI_MAX_MSG_LENGTH, Request,
    Response,
};
use pure_ipmi::{Config, StartError, Timeouts};
use pure_ipmi_model::ModelConfig;

/// IPMI 2.0 §20.1, table 20-2, written out byte by byte.
fn reference_device_id(b: &[u8]) -> Option<DeviceId> {
    if b.len() < 6 {
        return None;
    }
    let ids = b.len() >= 11;
    Some(DeviceId {
        device_id: b[0],
        device_revision: b[1],
        firmware_revision_1: b[2],
        firmware_revision_2: b[3],
        ipmi_version: b[4],
        additional_device_support: AdditionalSupport(b[5]),
        manufacturer_id: if ids {
            u32::from_le_bytes([b[6], b[7], b[8], 0])
        } else {
            0
        },
        product_id: if ids {
            u16::from_le_bytes([b[9], b[10]])
        } else {
            0
        },
        aux_firmware_revision: (b.len() >= 15).then(|| [b[11], b[12], b[13], b[14]]),
    })
}

proptest! {
    #[test]
    fn netfn_lun_is_bit_packing(b: u8, n in 0u8..0x40, l: u8) {
        prop_assert_eq!(split_netfn_lun(b), (b >> 2, b & 3));
        prop_assert_eq!(netfn_lun(n, l), (n << 2) | (l & 3));
        let (nn, ll) = split_netfn_lun(b);
        prop_assert_eq!(netfn_lun(nn, ll), b);
    }

    #[test]
    fn kcs_state_is_top_two_bits(s: u8) {
        prop_assert_eq!(kcs_state(s), s >> 6);
        prop_assert_eq!(KcsStatus(s).get(KcsStatus::STATE), s >> 6);
        prop_assert_eq!(KcsStatus(s).is_set(KcsStatus::OBF), s & 1 != 0);
        prop_assert_eq!(KcsStatus(s).is_set(KcsStatus::IBF), s & 2 != 0);
    }

    #[test]
    fn request_encode_matches_reference(netfn: u8, lun: u8, cmd: u8,
            data in prop::collection::vec(any::<u8>(), 0..280), cap in 0usize..300) {
        let req = Request { netfn, lun, cmd, data: &data };
        let mut out = vec![0u8; cap];
        let got = req.encode(&mut out);
        let need = 2 + data.len();
        let want = if netfn >= 0x40 || lun >= 4 {
            Err(EncodeError::FieldOutOfRange)
        } else if need > IPMI_MAX_MSG_LENGTH {
            Err(EncodeError::TooLong { len: need })
        } else if cap < need {
            Err(EncodeError::BufferTooSmall { need, have: cap })
        } else {
            Ok(need)
        };
        prop_assert_eq!(got, want);
        prop_assert_eq!(req.is_valid(), netfn < 0x40 && lun < 4 && need <= IPMI_MAX_MSG_LENGTH);
        prop_assert_eq!(req.response_netfn(), netfn | 1);
        prop_assert_eq!(req.len(), need);
        if let Ok(n) = got {
            let mut want = vec![(netfn << 2) | lun, cmd];
            want.extend_from_slice(&data);
            prop_assert_eq!(&out[..n], &want[..]);
            prop_assert_eq!(Request::decode(&out[..n]), Some(req));
        }
    }

    #[test]
    fn request_decode_any_bytes(bytes in prop::collection::vec(any::<u8>(), 0..300)) {
        let r = Request::decode(&bytes);
        prop_assert_eq!(r.is_some(), (2..=IPMI_MAX_MSG_LENGTH).contains(&bytes.len()));
        if let Some(r) = r {
            prop_assert_eq!(netfn_lun(r.netfn, r.lun), bytes[0]);
            prop_assert_eq!(r.cmd, bytes[1]);
            prop_assert_eq!(r.data, &bytes[2..]);
        }
    }

    #[test]
    fn response_answers_rule(rn in 0u8..0x40, rc: u8, qn in 0u8..0x40, qc: u8, cc: u8) {
        let bytes = [rn << 2, rc, cc];
        let rsp = Response::decode(&bytes).unwrap();
        let req = Request::new(qn, qc);
        prop_assert_eq!(rsp.answers(&req), rn == (qn | 1) && rc == qc);
        prop_assert_eq!(rsp.is_ok(), cc == 0);
        prop_assert_eq!(rsp.completion, CompletionCode(cc));
        let mut out = [0u8; 3];
        prop_assert_eq!(rsp.encode(&mut out), Ok(3));
        prop_assert_eq!(out, bytes);
    }

    #[test]
    fn completion_code_display(cc: u8) {
        let c = CompletionCode(cc);
        let s = format!("{c}");
        let prefix = format!("{cc:#04x} (");
        prop_assert!(s.starts_with(&prefix));
        prop_assert!(s.ends_with(')'));
        prop_assert_eq!(c.is_ok(), cc == 0);
    }

    #[test]
    fn device_id_matches_reference(bytes in prop::collection::vec(any::<u8>(), 0..20)) {
        let got = DeviceId::decode(&bytes).ok();
        prop_assert_eq!(got, reference_device_id(&bytes));
        if let Some(d) = got {
            prop_assert_eq!(d.ipmi_major(), bytes[4] & 0xf);
            prop_assert_eq!(d.ipmi_minor(), bytes[4] >> 4);
            prop_assert_eq!(d.firmware_major(), bytes[2] & 0x7f);
            prop_assert_eq!(d.firmware_minor(), bcd(bytes[3]));
            prop_assert_eq!(d.device_available(), bytes[2] & 0x80 == 0);
            prop_assert_eq!(d.provides_sdrs(), bytes[1] & 0x80 != 0);
            prop_assert_eq!(d.revision(), bytes[1] & 0xf);
            let (enc, n) = d.encode();
            prop_assert_eq!(DeviceId::decode(&enc[..n]).ok(), Some(d));
        }
    }

    #[test]
    fn bcd_reference(b: u8) {
        let digit = |n: u8| n.min(9);
        prop_assert_eq!(bcd(b), digit(b >> 4) * 10 + digit(b & 0xf));
    }

    #[test]
    fn bt_capabilities_reference(bytes in prop::collection::vec(any::<u8>(), 0..10)) {
        let got = BtCapabilities::decode(&bytes);
        prop_assert_eq!(got.is_some(), bytes.len() >= 5);
        if let Some(c) = got {
            prop_assert_eq!(&c.encode()[..], &bytes[..5]);
            prop_assert_eq!((c.req2rsp_secs, c.retries), (bytes[3], bytes[4]));
        }
    }

    #[test]
    fn layout_validity_and_access(size: u8, spacing: u8, shift: u8, v: u8, idx in 0u8..3) {
        let l = RegLayout { regspacing: spacing, regsize: size, regshift: shift };
        let want = matches!(size, 1 | 2 | 4)
            && u32::from(shift) + 8 <= u32::from(size) * 8
            && spacing >= size;
        prop_assert_eq!(l.is_valid(), want);
        prop_assert_eq!(l.offset(idx), usize::from(idx) * usize::from(spacing));
        if want && spacing <= 16 && spacing % size == 0 {
            let m = ArrayMmio::<16>::new();
            l.write(&m, idx, v);
            prop_assert_eq!(l.read(&m, idx), v);
            prop_assert!(l.offset(idx) + usize::from(size) <= l.span(3));
        }
    }

    #[test]
    fn transaction_bound_covers_every_state_machine_bound(
        ibf in 1u64..10_000, obf in 1u64..10_000, e0 in 1u64..10_000,
        req in 1u64..10_000, reset in 1u64..10_000, kr in 0u32..8, br in 0u8..8,
    ) {
        let cfg = Config {
            timeouts: Timeouts {
                ibf: ms(ibf), obf: ms(obf), error0_obf_wait: ms(e0),
                bt_req2rsp: ms(req), bt_reset_delay: ms(reset), ..Timeouts::LINUX
            },
            kcs_error_retries: kr,
            bt_retries: br,
            ..Config::LINUX
        };
        let b = cfg.transaction_bound();
        prop_assert!(b >= (ms(ibf) + ms(obf) + ms(e0)) * (kr + 1));
        prop_assert!(b >= ms(req) * (u32::from(br) + 2) + ms(reset));
        let kt = cfg.kcs_timing();
        prop_assert_eq!(kt.ibf_retry_us, i64::try_from(ibf * 1000).unwrap());
        prop_assert_eq!(kt.max_error_retries, kr);
        let bt = cfg.bt_timing();
        prop_assert_eq!(bt.req2rsp_us, i64::try_from(req * 1000).unwrap());
        prop_assert_eq!(bt.retries, br);
    }
}

#[test]
fn start_error_codes_are_linux() {
    assert_eq!(StartError::TooShort.completion_code(), CompletionCode(0xc7));
    assert_eq!(StartError::TooLong.completion_code(), CompletionCode(0xc8));
    assert_eq!(StartError::NotIdle.completion_code(), CompletionCode(0xd5));
    assert_eq!(StartError::Busy.completion_code(), CompletionCode(0xc0));
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    /// Any request a caller can encode reaches the BMC byte for byte over
    /// KCS, and the answer comes back whole.
    #[test]
    fn kcs_any_request_roundtrips(netfn in (0u8..0x20).prop_map(|n| n * 2), lun in 0u8..4, cmd: u8,
            data in prop::collection::vec(any::<u8>(), 0..=270)) {
        let (sim, mut kcs) = world(ModelConfig::default());
        let req = Request { netfn, lun, cmd, data: &data };
        let mut buf = [0u8; IPMI_MAX_MSG_LENGTH];
        let rsp = sim.run(kcs.transaction(&sim, &req, &mut buf)).unwrap();
        prop_assert_eq!(rsp.lun, lun);
        sim.with_device(|m, _| {
            let (n, l, c, d) = m.bmc.log.last().unwrap().clone();
            assert_eq!((n, l, c), (netfn, lun, cmd));
            assert_eq!(d, data);
            assert_eq!(m.bmc.stats.protocol_errors, 0);
        });
    }

    /// The same over BT, with a run of transactions so the sequence number
    /// moves, and any response length the model produces.
    #[test]
    fn bt_any_request_roundtrips(reqs in prop::collection::vec(
            (0u8..0x20, 0u8..4, any::<u8>(), prop::collection::vec(any::<u8>(), 0..=250)), 1..4)) {
        let (sim, mut bt) = world_bt(ModelConfig::default());
        let mut buf = [0u8; IPMI_MAX_MSG_LENGTH];
        for (i, (n, lun, cmd, data)) in reqs.iter().enumerate() {
            let req = Request { netfn: n * 2, lun: *lun, cmd: *cmd, data };
            prop_assert_eq!(usize::from(bt.sm().seq()), i);
            let rsp = sim.run(bt.transaction(&sim, &req, &mut buf)).unwrap();
            prop_assert!(rsp.answers(&req));
            sim.with_device(|m, _| {
                let (nn, ll, cc, d) = m.bmc.log.last().unwrap().clone();
                assert_eq!((nn, ll, cc), (n * 2, *lun, *cmd));
                assert_eq!(&d, data);
            });
        }
    }
}

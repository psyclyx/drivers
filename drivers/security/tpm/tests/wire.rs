//! Property tests of every `wire` encoder and decoder against a model
//! written here from TPM 2.0 Part 3 (command/response layouts) and the
//! structures in Linux `tpm2-cmd.c`, independently of the crate's
//! `CmdWriter`/`RespReader`.

use proptest::prelude::*;
use tpm::wire::alg::{Alg, Digest, MAX_DIGEST_SIZE};
use tpm::wire::buf::BufError;
use tpm::wire::cmd::{self, EMPTY_AUTH_SIZE, RS_PW, StartupType, cap};
use tpm::wire::header::{HEADER_SIZE, Header, cc, st};
use tpm::wire::object::{self, SessionType};
use tpm::wire::resp::{self, AllocationError, MAX_PCR_BANKS};

/// A command as the model builds it: header then `body`.
fn model_cmd(tag: u16, code: u32, body: &[u8]) -> Vec<u8> {
    let mut v = Header::new(tag, (HEADER_SIZE + body.len()) as u32, code)
        .to_bytes()
        .to_vec();
    v.extend_from_slice(body);
    v
}

/// A response as a TPM sends it: `TPM2_ST_NO_SESSIONS`, success, `body`.
fn model_resp(body: &[u8]) -> Vec<u8> {
    model_cmd(st::NO_SESSIONS, 0, body)
}

/// Run `enc` into a buffer of exactly `cap` bytes; on success the bytes
/// written, on overflow the error.
fn encode(
    cap: usize,
    enc: impl Fn(&mut [u8]) -> Result<usize, BufError>,
) -> Result<Vec<u8>, BufError> {
    let mut b = vec![0u8; cap];
    enc(&mut b).map(|n| b[..n].to_vec())
}

/// An encoder agrees with the model at every buffer size: the exact bytes
/// when the buffer holds them, `Overflow { need, have }` when it does not.
fn check_encoder(
    want: &[u8],
    cap: usize,
    enc: impl Fn(&mut [u8]) -> Result<usize, BufError>,
) -> Result<(), TestCaseError> {
    let got = encode(cap, enc);
    if cap >= want.len() {
        prop_assert_eq!(got.unwrap(), want.to_vec());
    } else if cap < HEADER_SIZE {
        prop_assert!(
            matches!(got, Err(BufError::Overflow { .. })),
            "unexpected result"
        );
    } else {
        prop_assert_eq!(
            got,
            Err(BufError::Overflow {
                need: want.len(),
                have: cap
            })
        );
    }
    Ok(())
}

fn startup_type() -> impl Strategy<Value = StartupType> {
    prop_oneof![Just(StartupType::Clear), Just(StartupType::State)]
}

/// Hash algorithms with and without a size Linux knows.
fn alg() -> impl Strategy<Value = Alg> {
    prop_oneof![
        Just(Alg::SHA1),
        Just(Alg::SHA256),
        Just(Alg::SHA384),
        Just(Alg::SHA512),
        Just(Alg::SM3_256),
        any::<u16>().prop_map(Alg),
    ]
}

/// `hash_digest_size[]` for the algorithms in `tpm2_hash_map`.
fn model_digest_size(a: Alg) -> Option<u16> {
    match a.0 {
        0x0004 => Some(20),
        0x000B | 0x0012 => Some(32),
        0x000C => Some(48),
        0x000D => Some(64),
        _ => None,
    }
}

proptest! {
    #[test]
    fn startup_shutdown_self_test(su in startup_type(), full: bool, cap in 0usize..24) {
        let su_bytes = (su as u16).to_be_bytes();
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::STARTUP, &su_bytes), cap, |b| cmd::startup(b, su))?;
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::SHUTDOWN, &su_bytes), cap, |b| cmd::shutdown(b, su))?;
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::SELF_TEST, &[u8::from(full)]), cap, |b| cmd::self_test(b, full))?;
    }

    #[test]
    fn get_random_encodes(bytes: u16, cap in 0usize..24) {
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::GET_RANDOM, &bytes.to_be_bytes()), cap, |b| cmd::get_random(b, bytes))?;
    }

    #[test]
    fn capability_shortcuts(property: u32, cap_len in 0usize..32) {
        let mut body = cap::TPM_PROPERTIES.to_be_bytes().to_vec();
        body.extend(property.to_be_bytes());
        body.extend(1u32.to_be_bytes());
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::GET_CAPABILITY, &body), cap_len, |b| cmd::get_tpm_pt(b, property))?;
        let mut body = cap::PCRS.to_be_bytes().to_vec();
        body.extend(0u32.to_be_bytes());
        body.extend(1u32.to_be_bytes());
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::GET_CAPABILITY, &body), cap_len, cmd::get_pcr_allocation)?;
    }

    #[test]
    fn pcr_read_encodes(pcr in 0u32..32, a in alg(), cap in 0usize..32) {
        // TPML_PCR_SELECTION with one TPMS_PCR_SELECTION of three bytes.
        let mut body = 1u32.to_be_bytes().to_vec();
        body.extend(a.0.to_be_bytes());
        body.push(3);
        let mut sel = [0u8; 3];
        if pcr < 24 {
            sel[(pcr / 8) as usize] |= 1 << (pcr % 8);
        }
        body.extend(sel);
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::PCR_READ, &body), cap, |b| cmd::pcr_read(b, pcr, a))?;
    }

    #[test]
    fn pcr_extend_encodes(
        pcr in 0u32..24,
        banks in prop::collection::vec((alg(), prop::array::uniform32(any::<u8>()), 0u16..=80), 0..5),
        cap in 0usize..300,
    ) {
        let digests: Vec<Digest> = banks
            .iter()
            .map(|(a, b, _)| {
                let mut bytes = [0u8; MAX_DIGEST_SIZE];
                bytes[..32].copy_from_slice(b);
                bytes[32..].copy_from_slice(b);
                Digest { alg: *a, bytes }
            })
            .collect();
        let sizes: Vec<u16> = banks.iter().map(|(_, _, s)| *s).collect();
        // Handle, the empty password session (TPMS_AUTH_COMMAND), the
        // TPML_DIGEST_VALUES with each digest cut to its bank's size.
        let mut body = pcr.to_be_bytes().to_vec();
        body.extend(9u32.to_be_bytes());
        body.extend(RS_PW.to_be_bytes());
        body.extend([0, 0, 0, 0, 0]);
        prop_assert_eq!(body.len(), 4 + EMPTY_AUTH_SIZE);
        body.extend((digests.len() as u32).to_be_bytes());
        for (d, s) in digests.iter().zip(&sizes) {
            body.extend(d.alg.0.to_be_bytes());
            body.extend(&d.bytes[..usize::from(*s).min(MAX_DIGEST_SIZE)]);
        }
        check_encoder(&model_cmd(st::SESSIONS, cc::PCR_EXTEND, &body), cap, |b| cmd::pcr_extend(b, pcr, &digests, &sizes))?;
    }

    #[test]
    fn pcr_read_decodes(
        a: u16,
        select in prop::collection::vec(any::<u8>(), 0..8),
        digest in prop::collection::vec(any::<u8>(), 0..70),
        cut in 0usize..100,
    ) {
        // struct tpm2_pcr_read_out.
        let mut body = 7u32.to_be_bytes().to_vec();
        body.extend(1u32.to_be_bytes());
        body.extend(a.to_be_bytes());
        body.push(select.len() as u8);
        body.extend(&select);
        body.extend(1u32.to_be_bytes());
        body.extend((digest.len() as u16).to_be_bytes());
        body.extend(&digest);
        let r = model_resp(&body);
        prop_assert_eq!(resp::pcr_read(&r).unwrap(), &digest[..]);
        // Any proper prefix is a truncation, never a panic or a short digest.
        let cut = HEADER_SIZE + cut.min(body.len().saturating_sub(1));
        prop_assert!(matches!(resp::pcr_read(&r[..cut]), Err(BufError::Truncated { .. })), "unexpected result");
    }

    #[test]
    fn tpm_pt_decodes(property: u32, value: u32, empty: bool, cut in 0usize..17) {
        // struct tpm2_get_cap_out.
        let mut body = vec![0u8];
        body.extend(cap::TPM_PROPERTIES.to_be_bytes());
        body.extend(u32::from(!empty).to_be_bytes());
        if !empty {
            body.extend(property.to_be_bytes());
            body.extend(value.to_be_bytes());
        }
        let r = model_resp(&body);
        let want = if empty { None } else { Some((property, value)) };
        prop_assert_eq!(resp::tpm_pt(&r), Ok(want));
        if cut < body.len() {
            prop_assert!(matches!(resp::tpm_pt(&r[..HEADER_SIZE + cut]), Err(BufError::Truncated { .. })), "unexpected result");
        }
    }

    #[test]
    fn pcr_allocation_decodes(
        sels in prop::collection::vec((alg(), prop::collection::vec(any::<u8>(), 0..10)), 0..11),
    ) {
        let mut body = vec![0u8];
        body.extend(cap::PCRS.to_be_bytes());
        body.extend((sels.len() as u32).to_be_bytes());
        for (a, bits) in &sels {
            body.extend(a.0.to_be_bytes());
            body.push(bits.len() as u8);
            body.extend(bits);
        }
        let got = resp::pcr_allocation(&model_resp(&body));
        // The model of tpm2_get_pcr_allocation: too many banks first, then
        // skip empty selections (the first 8 bytes decide), reject a
        // duplicate among the kept ones.
        let want = (|| {
            if sels.len() > MAX_PCR_BANKS {
                return Err(AllocationError::TooManyBanks(sels.len() as u32));
            }
            let mut kept: Vec<(Alg, u16)> = Vec::new();
            for (a, bits) in &sels {
                if bits.iter().take(8).all(|b| *b == 0) {
                    continue;
                }
                if kept.iter().any(|(k, _)| k == a) {
                    return Err(AllocationError::DuplicateBank(*a));
                }
                kept.push((*a, model_digest_size(*a).unwrap_or(0)));
            }
            Ok(kept)
        })();
        match (got, want) {
            (Ok(banks), Ok(kept)) => {
                let got: Vec<(Alg, u16)> = banks.as_slice().iter().map(|b| (b.alg, b.digest_size)).collect();
                prop_assert_eq!(&got, &kept);
                for (i, (_, s)) in kept.iter().enumerate() {
                    prop_assert_eq!(banks.sizes()[i], *s);
                }
                for (a, s) in &kept {
                    prop_assert_eq!(banks.find(*a).map(|b| b.digest_size), Some(*s));
                }
            }
            (got, want) => prop_assert_eq!(got.map(|_| ()), want.map(|_| ())),
        }
    }

    #[test]
    fn digest_sizes_and_slices(a in alg(), bytes in prop::collection::vec(any::<u8>(), 0..100)) {
        prop_assert_eq!(a.digest_size(), model_digest_size(a));
        let d = Digest::new(a, &bytes);
        let n = bytes.len().min(MAX_DIGEST_SIZE);
        prop_assert_eq!(&d.bytes[..n], &bytes[..n]);
        prop_assert!(d.bytes[n..].iter().all(|b| *b == 0));
        let want = model_digest_size(a).map_or(MAX_DIGEST_SIZE, usize::from);
        prop_assert_eq!(d.as_slice().len(), want);
    }
}

/// `TPMS_AUTH_COMMAND` of a session without nonce and hmac, with its size.
fn model_auth(session: u32) -> Vec<u8> {
    let mut v = 9u32.to_be_bytes().to_vec();
    v.extend(session.to_be_bytes());
    v.extend([0; 5]);
    v
}
/// A `TPM2B`.
fn model_2b(bytes: &[u8]) -> Vec<u8> {
    let mut v = (bytes.len() as u16).to_be_bytes().to_vec();
    v.extend(bytes);
    v
}
fn words(all: &[u16]) -> Vec<u8> {
    all.iter().flat_map(|w| w.to_be_bytes()).collect()
}

proptest! {
    #[test]
    fn create_primary_encodes(hierarchy: u32, cap in 0usize..200) {
        let mut public = words(&[0x23, 0x0b, 0x0003, 0x0472, 0, 6, 128, 0x43, 0x10, 3, 0x10]);
        public.extend(model_2b(&[0; 32]));
        public.extend(model_2b(&[0; 32]));
        let mut body = hierarchy.to_be_bytes().to_vec();
        body.extend(model_auth(RS_PW));
        body.extend(model_2b(&[0; 4]));
        body.extend(model_2b(&public));
        body.extend([0; 6]);
        check_encoder(&model_cmd(st::SESSIONS, cc::CREATE_PRIMARY, &body), cap, |b| object::create_primary(b, hierarchy))?;
    }

    #[test]
    fn seal_encodes(
        parent: u32,
        secret in prop::collection::vec(any::<u8>(), 0..129),
        policy: [u8; 32],
        cap in 0usize..300,
    ) {
        let mut sensitive = vec![0, 0];
        sensitive.extend(model_2b(&secret));
        let mut public = words(&[8, 0x0b, 0, 0x0412]);
        public.extend(model_2b(&policy));
        public.extend(words(&[0x10, 0]));
        let mut body = parent.to_be_bytes().to_vec();
        body.extend(model_auth(RS_PW));
        body.extend(model_2b(&sensitive));
        body.extend(model_2b(&public));
        body.extend([0; 6]);
        check_encoder(&model_cmd(st::SESSIONS, cc::CREATE, &body), cap, |b| object::seal(b, parent, &secret, &policy))?;
    }

    #[test]
    fn load_and_unseal_encode(
        parent: u32,
        session: u32,
        private in prop::collection::vec(any::<u8>(), 0..200),
        public in prop::collection::vec(any::<u8>(), 0..100),
        cap in 0usize..350,
    ) {
        let mut body = parent.to_be_bytes().to_vec();
        body.extend(model_auth(RS_PW));
        body.extend(model_2b(&private));
        body.extend(model_2b(&public));
        check_encoder(&model_cmd(st::SESSIONS, cc::LOAD, &body), cap, |b| object::load(b, parent, &private, &public))?;
        let mut body = parent.to_be_bytes().to_vec();
        body.extend(model_auth(session));
        check_encoder(&model_cmd(st::SESSIONS, cc::UNSEAL, &body), cap, |b| object::unseal(b, parent, session))?;
    }

    #[test]
    fn sessions_encode(
        session: u32,
        nonce: [u8; 16],
        digest in prop::option::of(any::<[u8; 32]>()),
        bank in alg(),
        pcrs in 0u32..1 << 24,
        cap in 0usize..80,
    ) {
        let mut body = [0x4000_0007u32.to_be_bytes(); 2].concat();
        body.extend(model_2b(&nonce));
        body.extend([0, 0, 1, 0, 0x10, 0, 0x0b]);
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::START_AUTH_SESS, &body), cap, |b| {
            object::start_session(b, SessionType::Policy, &nonce)
        })?;
        let mut body = session.to_be_bytes().to_vec();
        body.extend(model_2b(digest.as_ref().map_or(&[], |d| &d[..])));
        body.extend(1u32.to_be_bytes());
        body.extend(bank.0.to_be_bytes());
        body.extend([3, pcrs as u8, (pcrs >> 8) as u8, (pcrs >> 16) as u8]);
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::POLICY_PCR, &body), cap, |b| {
            object::policy_pcr(b, session, digest.as_ref(), bank, pcrs)
        })?;
        let handle = session.to_be_bytes();
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::POLICY_GET_DIGEST, &handle), cap, |b| object::policy_digest(b, session))?;
        check_encoder(&model_cmd(st::NO_SESSIONS, cc::FLUSH_CONTEXT, &handle), cap, |b| object::flush(b, session))?;
        let mut body = 16u32.to_be_bytes().to_vec();
        body.extend(model_auth(RS_PW));
        check_encoder(&model_cmd(st::SESSIONS, cc::PCR_RESET, &body), cap, |b| object::pcr_reset(b, 16))?;
    }

    #[test]
    fn object_answers_decode(
        value: u32,
        a in prop::collection::vec(any::<u8>(), 0..200),
        b in prop::collection::vec(any::<u8>(), 0..100),
        digest: [u8; 32],
        cut in 0usize..320,
    ) {
        prop_assert_eq!(object::handle(&model_resp(&value.to_be_bytes())), Ok(value));
        // parameterSize, then the parameters.
        let mut body = value.to_be_bytes().to_vec();
        body.extend(model_2b(&a));
        let secret = model_resp(&body);
        prop_assert_eq!(object::unsealed(&secret), Ok(&a[..]));
        body.extend(model_2b(&b));
        let whole = model_resp(&body);
        prop_assert_eq!(object::sealed(&whole), Ok((&a[..], &b[..])));
        let cut = HEADER_SIZE + cut.min(body.len() - 1);
        prop_assert!(object::sealed(&whole[..cut]).is_err(), "unexpected result");
        prop_assert_eq!(object::digest(&model_resp(&model_2b(&digest))), Ok(digest));
        prop_assert!(object::digest(&model_resp(&model_2b(&digest[1..]))).is_err(), "unexpected result");
    }
}

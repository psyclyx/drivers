//! What a policy over PCRs comes to, on a TPM that takes the caller's word
//! in a trial session.

mod common;

use common::*;
use tpm::wire::alg::Alg;
use tpm_model::ModelConfig;
use tpm_model::sha::sha256;

const PCRS: u32 = 1 << 7;

/// `TPM2_PolicyPCR` (Part 3 §23.7) over one SHA-256 bank.
fn expected(pcr: &[u8]) -> [u8; 32] {
    let mut all = vec![0; 32];
    all.extend([0, 0, 1, 0x7f, 0, 0, 0, 1, 0, 0x0b, 3, 0x80, 0, 0]);
    all.extend(sha256(pcr));
    sha256(&all)
}

/// Found on a ThinkPad T480s: its ST33 puts an empty digest into the
/// policy of a trial session, so what was sealed "to the PCRs as they are"
/// never opened. libtpms has the PCRs there, so QEMU did not show it.
#[test]
fn a_policy_without_a_digest_is_about_the_pcrs_now() {
    let (sim, mut ctrl) = world(ModelConfig::tis());
    let mut b = buf();
    bring_up(&sim, &mut ctrl, &mut b);
    for value in [None, Some([5; 32])] {
        if let Some(v) = value {
            let all: Vec<_> = ctrl.banks().as_slice().iter().collect();
            let all: Vec<_> = all.iter().map(|k| tpm::Digest::new(k.alg, &v)).collect();
            sim.run(ctrl.pcr_extend(&sim, &mut b, 7, &all)).unwrap();
        }
        let pcr = sim.with_device(|m, _| m.responder().pcr(Alg::SHA256, 7).unwrap().to_vec());
        let now = sim.run(ctrl.pcr_policy(&sim, &mut b, None, Alg::SHA256, PCRS));
        assert_eq!(now, Ok(expected(&pcr)));
        // The same said by the caller, and another value that it is not yet.
        for pcr in [&pcr[..], &[9; 32]] {
            let digest = sha256(pcr);
            let said = ctrl.pcr_policy(&sim, &mut b, Some(&digest), Alg::SHA256, PCRS);
            assert_eq!(sim.run(said), Ok(expected(pcr)));
        }
    }
}

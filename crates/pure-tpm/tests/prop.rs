//! Property tests through the model: random byte counts come back exactly
//! as the responder's RNG produced them over both interfaces, any sequence
//! of PCR extends reads back as the SHA-256 chain, and the FIFO transfer
//! survives arbitrary burst counts.

mod common;

use common::*;
use proptest::prelude::*;
use pure_tpm::ctrl::Interface;
use pure_tpm::{Alg, Controller, Digest};
use pure_tpm_model::{ModelConfig, TisConfig};

fn random_roundtrip<X: Interface>(sim: &S, ctrl: &mut Controller<X>, n: usize) -> bool {
    let mut b = buf();
    let expected = sim.with_device(|m, _| m.responder().peek_random(n));
    let mut out = vec![0u8; n];
    let got = sim.run(ctrl.get_random(sim, &mut b, &mut out)).unwrap();
    got == n && out == expected
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(32))]

    #[test]
    fn get_random_any_length(n in 1usize..=128, burst in 1u16..=96, crb: bool) {
        if crb {
            let (sim, mut ctrl) = world_crb(ModelConfig::crb().instant());
            let mut b = buf();
            bring_up(&sim, &mut ctrl, &mut b);
            prop_assert!(random_roundtrip(&sim, &mut ctrl, n));
        } else {
            let cfg = ModelConfig { tis: TisConfig { burst_count: burst, ..TisConfig::default() }, ..ModelConfig::tis().instant() };
            let (sim, mut ctrl) = world(cfg);
            let mut b = buf();
            bring_up(&sim, &mut ctrl, &mut b);
            prop_assert!(random_roundtrip(&sim, &mut ctrl, n));
        }
    }

    #[test]
    fn pcr_extends_chain(pcr in 0u32..24, digests in prop::collection::vec(prop::array::uniform32(any::<u8>()), 1..5), burst in 1u16..=64) {
        let cfg = ModelConfig { tis: TisConfig { burst_count: burst, ..TisConfig::default() }, ..ModelConfig::tis().instant() };
        let (sim, mut ctrl) = world(cfg);
        let mut b = buf();
        bring_up(&sim, &mut ctrl, &mut b);
        for d in &digests {
            let ds = [Digest::new(Alg::SHA1, &d[..20]), Digest::new(Alg::SHA256, d)];
            sim.run(ctrl.pcr_extend(&sim, &mut b, pcr, &ds)).unwrap();
        }
        let mut got = Digest::zero(Alg::SHA256);
        sim.run(ctrl.pcr_read(&sim, &mut b, pcr, &mut got)).unwrap();
        prop_assert_eq!(got.as_slice(), &chain256(&digests)[..]);
        // Every other PCR is still zero.
        let other = (pcr + 1) % 24;
        let mut z = Digest::zero(Alg::SHA256);
        sim.run(ctrl.pcr_read(&sim, &mut b, other, &mut z)).unwrap();
        prop_assert_eq!(z.as_slice(), &[0u8; 32][..]);
    }
}

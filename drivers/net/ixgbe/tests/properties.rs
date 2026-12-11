//! Property tests against the model: frames of any size survive the
//! round trip, any module EEPROM read over the bit-banged I2C bus is
//! classified as the pure codec classifies its bytes, and the checksum
//! walk over the device agrees with the walk over the image.

mod common;

use common::*;
use ixgbe::nvm::checksum_of_image;
use ixgbe::rx::Rx;
use ixgbe::wire::sfp::{SffId, SfpPolicy, classify};
use ixgbe::{Error, Unsupported};
use ixgbe_model::ModelConfig;
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, .. ProptestConfig::default() })]

    #[test]
    fn frames_round_trip(len in 60usize..1514, n in 1usize..4) {
        let (sim, _ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
        let posted = posted_addrs(&bufs);
        for i in 0..n {
            let mut f = test_frame(len);
            f[20] = i as u8;
            let (_b, h) = transmit(&sim, &mut tx, &f);
            let out = sim.with_device(|m, _| m.take_transmitted()).unwrap();
            prop_assert_eq!(&out, &f);
            prop_assert!(tx.reclaim(&sim, &h));
            let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &f) else {
                return Err(TestCaseError::fail("not received"));
            };
            prop_assert_eq!(frame_bytes(&bufs, &posted, &fr), f);
        }
    }

    #[test]
    fn modules_classify_over_i2c_as_over_bytes(
        bytes in proptest::collection::vec(any::<u8>(), 16),
        sfp in any::<bool>(),
        lan in 0u8..2,
    ) {
        let mut e = [0u8; 256];
        let at = [0usize, 3, 6, 8, 12, 14, 15, 0x25, 0x26, 0x27, 0x3C];
        for (i, a) in at.iter().enumerate() {
            e[*a] = bytes[i];
        }
        if sfp {
            e[0] = 3;
        }
        let cfg = ModelConfig { sfp: Some(e), lan_id: lan, ..ModelConfig::default() };
        let (sim, mut ctrl) = world(cfg);
        let want = classify(&SffId::from_eeprom(&e), lan, SfpPolicy::default());
        let got = sim.run(ctrl.reset(&sim));
        match want {
            Ok(m) => {
                // An unknown module type has no init sequence: setup skips it.
                prop_assert!(got.is_ok(), "{got:?}");
                prop_assert_eq!(ctrl.phy().sfp, Some(m));
            }
            Err(_) => prop_assert!(
                matches!(got, Err(Error::Unsupported(Unsupported::SfpModule { .. } | Unsupported::Qsfp))),
                "{:?}", got
            ),
        }
    }

    #[test]
    fn checksum_walk_over_the_device_matches_the_image(
        ptrs in proptest::collection::vec(0x60u16..0x3F0, 13),
        lens in proptest::collection::vec(0u16..0x30, 13),
        which in 0usize..3,
    ) {
        let cfg = [ModelConfig::default(), ModelConfig::x540(), ModelConfig::x550()][which].clone();
        let kind = cfg.info().checksum;
        let (sim, mut ctrl) = world(cfg);
        let image = sim.with_device(|m, _| {
            let w = m.nvm_mut();
            for i in 0..13 {
                let p = 0x02 + i;
                if p == 0x0F { continue; }
                w[p] = ptrs[i];
                w[usize::from(ptrs[i])] = lens[i];
            }
            // make the stored word right for this image (it is not summed)
            let (c, _) = checksum_of_image(kind, w).unwrap_or((0, 0));
            w[0x3F] = c;
            w.clone()
        });
        let r = sim.run(ctrl.validate_nvm_checksum(&sim));
        match checksum_of_image(kind, &image) {
            Ok((c, s)) if c == s => prop_assert_eq!(r.ok(), Some(c)),
            Ok(_) => prop_assert!(r.is_err()),
            Err(_) => prop_assert!(r.is_err()),
        }
    }
}

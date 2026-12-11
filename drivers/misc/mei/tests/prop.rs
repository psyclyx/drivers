//! Property tests against the model: any message up to the client's MTU
//! survives the round trip through circular buffers of any depth, split
//! into whatever fragments the two depths force.

mod common;

use common::*;
use hw::time::ms;
use mei_model::{ECHO_UUID, ModelConfig};
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]

    #[test]
    fn echo_survives_any_depths(
        hdepth in 4u8..=128,
        // The firmware does not fragment HBM: the enumeration response
        // (10 slots with its header) must fit its buffer.
        medepth in 10u8..=128,
        lens in prop::collection::vec(0usize..=4096, 1..4),
        seed: u8,
    ) {
        let cfg = ModelConfig { hbuf_depth: hdepth, me_depth: medepth, ..ModelConfig::default() };
        // A 4-slot buffer moves 12 bytes per firmware round trip: give
        // whole messages time.
        let mut config = config_for(&cfg);
        config.timeouts.send = config.timeouts.send.with_limit(hw::time::s(1));
        config.timeouts.recv = config.timeouts.recv.with_limit(hw::time::s(1));
        let (sim, mut ctrl) = world_with(cfg, &config);
        bring_up(&sim, &mut ctrl);
        let mut c = ctrl.open(&ECHO_UUID).unwrap();
        sim.run(ctrl.connect(&sim, &mut c, &mut nothing_else)).unwrap();
        let mut buf = vec![0u8; 4096];
        for (k, &len) in lens.iter().enumerate() {
            let msg: Vec<u8> = (0..len).map(|i| (i as u8).wrapping_mul(31).wrapping_add(seed ^ k as u8)).collect();
            sim.run(ctrl.send(&sim, &mut c, &msg, &mut nothing_else)).unwrap();
            let n = sim.run(ctrl.recv(&sim, &mut c, &mut buf, &mut nothing_else)).unwrap();
            prop_assert_eq!(&buf[..n], &msg[..]);
        }
        sim.advance(ms(1));
        let frags = sim.with_device(|m, _| m.stats.client_fragments);
        let per = (usize::from(hdepth) * 4 - 4).min(511);
        let want: usize = lens.iter().map(|&l| l.div_ceil(per).max(1)).sum();
        prop_assert_eq!(frags as usize, want);
        prop_assert_eq!(sim.with_device(|m, _| m.stats.overruns), 0);
    }
}

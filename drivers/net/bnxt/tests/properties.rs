//! Property tests against the model: any frame, split into any buffers
//! with any offloads, comes back intact on every generation; a firmware
//! status on any mandatory bring-up command surfaces as exactly that
//! status.

mod common;

use bnxt::wire::HwrmErr;
use bnxt::wire::hwrm::req_type as rt;
use bnxt::{Error, Fault, TxFlags};
use bnxt_model::{Fault as MFault, ModelConfig};
use common::*;
use proptest::prelude::*;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]

    #[test]
    fn frames_round_trip(
        gen_idx in 0usize..4,
        frames in proptest::collection::vec((60usize..9000, 1usize..=4, any::<bool>(), any::<u8>()), 1..12),
    ) {
        let chip_num = [P3, P4, P5, P7][gen_idx];
        let (sim, mut ctrl) = world(ModelConfig { loopback: true, ..chip(chip_num) });
        bring_up(&sim, &mut ctrl);
        let mut eth = open_eth(&sim, &mut ctrl, true);
        let mac = ctrl.detected().mac().octets();
        for (len, parts, csum, seed) in frames {
            let data = frame(mac, len, seed);
            let step = len.div_ceil(parts);
            let bufs: Vec<_> = data.chunks(step).map(|c| tx_buf(&sim, c)).collect();
            let segs: Vec<_> = bufs.iter().map(|(_, s)| *s).collect();
            let flags = TxFlags { l4_csum: csum, ..TxFlags::default() };
            let h = eth.tx.transmit(&sim, &segs, flags).unwrap();
            prop_assert_eq!(usize::from(h.bds), segs.len() + usize::from(csum));
            sim.tick();
            let d = eth.tx.reap(&sim).unwrap().unwrap();
            prop_assert_eq!(d.freed, u32::from(h.bds));
            let r = eth.rx.receive(&sim).unwrap().unwrap();
            let mut got = read_back(&eth.bufs[usize::from(r.slot)], usize::from(r.len));
            while let Some(a) = eth.rx.take_agg(&sim) {
                let a = a.unwrap();
                got.extend(read_back(&eth.agg_bufs[usize::from(a.slot)], usize::from(a.len)));
            }
            prop_assert_eq!(got, data);
            eth.refill(&sim);
            eth.tx.update(&sim);
            eth.rx.update(&sim);
        }
        prop_assert_eq!(sim.with_device(|m, _| m.db_errors()), 0);
    }

    #[test]
    fn a_mandatory_command_failure_is_reported_as_its_status(
        which in 0usize..5,
        code in prop_oneof![1u16..0x14, Just(0xfffe), Just(0xffff)],
    ) {
        let req = [rt::FUNC_RESET, rt::FUNC_QCAPS, rt::QUEUE_QPORTCFG, rt::FUNC_DRV_RGTR, rt::VER_GET][which];
        let (sim, mut ctrl) = world(ModelConfig::default());
        sim.with_device(|m, _| {
            m.inject(MFault::Fail { req_type: req, code });
            // VER_GET is retried once: fail both tries.
            if req == rt::VER_GET {
                m.inject(MFault::Fail { req_type: req, code });
            }
        });
        let e = sim.run(ctrl.enable(&sim)).unwrap_err();
        prop_assert_eq!(e, Error::Device(Fault::Hwrm { req_type: req, code: HwrmErr(code) }));
        prop_assert_eq!(ctrl.state(), bnxt::State::New);
    }
}

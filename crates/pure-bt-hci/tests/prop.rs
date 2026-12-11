//! Property tests through the model: whatever the host's send pattern and
//! the controller's completion timing, the host never puts more packets
//! into the controller than it has buffers, and every credit comes back.

mod common;

use common::*;
use proptest::prelude::*;
use pure_bt_hci::ctrl::TxError;
use pure_bt_hci::wire::data::{ACL_START, AclHeader};
use pure_bt_hci::{BdAddr, Config, PacketType};
use pure_bt_hci_model::ModelConfig;
use pure_hw::{DmaBuffer, Segment};

#[derive(Debug, Clone)]
enum Step {
    Send(u8),
    Advance(u16),
    Poll,
}

fn step() -> impl Strategy<Value = Step> {
    prop_oneof![
        (1u8..6).prop_map(Step::Send),
        (0u16..3000).prop_map(Step::Advance),
        Just(Step::Poll),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]
    #[test]
    fn controller_buffers_never_overrun(pkts in 1u16..6, latency_us in 0u64..4000, steps in proptest::collection::vec(step(), 1..60)) {
        let mut m = ModelConfig::dual_mode();
        m.acl_pkts = pkts;
        m.nocp_latency = core::time::Duration::from_micros(latency_us);
        let (sim, mut hci) = bring_up(m, Config::LINUX);
        let h = sim.run(hci.create_connection(&sim, BdAddr::from_msb([0, 0x11, 0x22, 0x33, 0x44, 0x55]))).unwrap().handle;
        let mut buf = sim.alloc(64, 8);
        buf.write_bytes(0, &AclHeader { handle: h, pb: ACL_START, bc: 0, dlen: 2 }.to_bytes());
        let seg = Segment::new(buf.bus_addr(), 6);
        let mut accepted = 0u32;
        for s in steps {
            match s {
                Step::Send(n) => for _ in 0..n {
                    match hci.send_data(&sim, PacketType::Acl, h, seg, accepted) {
                        Ok(()) => accepted += 1,
                        Err(TxError::NoCredit) => break,
                        Err(e) => prop_assert!(false, "{e:?}"),
                    }
                },
                Step::Advance(us) => sim.advance(core::time::Duration::from_micros(u64::from(us))),
                Step::Poll => while hci.poll(&sim).unwrap().is_some() {},
            }
            let f = hci.flow();
            prop_assert_eq!(u32::from(f.acl.cnt) + u32::from(f.conn(h).unwrap().sent), u32::from(pkts));
        }
        prop_assert!(hci.transport().with(|c| c.acl_in_flight_max) <= u32::from(pkts));
        // Drain: every credit returns.
        sim.advance(core::time::Duration::from_millis(10));
        while hci.poll(&sim).unwrap().is_some() {}
        prop_assert_eq!(hci.flow().acl.cnt, pkts);
        let rx = hci.transport().with(|c| c.conns[0].acl_rx.len());
        prop_assert_eq!(rx as u32, accepted);
    }
}

//! Clocks of DDR and the system cache as votes on the fast path.
use cmd_db::{Db, aux::Bcm};
use proptest::prelude::*;
use rpmh::{
    Set,
    bcm::{COMMIT, MAX, VALID, Vote},
    dcvs::{Memory, Node},
};
use rpmh_model::{Model, database};

const MC4: u32 = 0x5_0100;
const SH5: u32 = 0x5_0104;
const BOTH: u32 = COMMIT | VALID;
/// 4 bytes in units of 300 MB/s, and 32 bytes in units of 1.6 GB/s.
fn nodes() -> [Node; 2] {
    let bcm = |unit: u32, width: u16| {
        let mut b = [0; 8];
        b[..4].copy_from_slice(&unit.to_le_bytes());
        b[4..6].copy_from_slice(&width.to_le_bytes());
        b
    };
    let raw = database(&[
        ("MC4", MC4, &bcm(300_000, 4)),
        ("SH5", SH5, &bcm(1_600_999, 32)),
        ("MC5", 0x5_0108, &bcm(999, 4)),
    ]);
    let db = Db::new(&raw[..]).unwrap();
    // The unit is too small, and the name is not there.
    assert_eq!(Node::find(&db, "MC5"), None);
    assert_eq!(Node::find(&db, "MC6"), None);
    ["MC4", "SH5"].map(|n| Node::find(&db, n).unwrap())
}
#[test]
fn a_governor() {
    let h = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut rsc = Model::default();
    let [ddr, cache] = nodes();
    let mut m = h.run(Memory::start(&h, &mut rsc, ddr, cache)).unwrap();
    for addr in [MC4, SH5] {
        assert_eq!(rsc.kept(Set::Sleep, addr), Some(BOTH));
        assert_eq!(rsc.kept(Set::Wake, addr), Some(BOTH | 1));
        assert_eq!(rsc.active(addr), None);
    }
    let mut set = |ddr, cache| {
        let f = m.set(&h, &mut rsc, ddr, cache);
        let r = h.run(f);
        (r, m.khz())
    };
    assert_eq!(set(None, None), (Ok(()), [0; 2]));
    // 2092800 * 4 / 300 and 1200000 * 32 / 1600.
    assert_eq!(set(Some(2_092_800), None), (Ok(()), [2_092_800, 0]));
    let both = [2_092_800, 1_200_000];
    assert_eq!(set(None, Some(1_200_000)), (Ok(()), both));
    assert_eq!(set(Some(547_200), Some(0)), (Ok(()), [547_200, 0]));
    assert_eq!(
        rsc.fired,
        [
            [BOTH | MAX, BOTH],
            [BOTH | MAX, BOTH | MAX],
            [BOTH + 7296, BOTH]
        ]
    );
    // The last request is still on its way.
    rsc.stuck = Some(hw::Kind::Timeout);
    let r = h.run(m.set(&h, &mut rsc, Some(1), None));
    assert_eq!((r, m.khz()), (Err(hw::Kind::Timeout), [547_200, 0]));
    assert_eq!(rsc.fired.len(), 3);
}
#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut rsc = Model::default();
    let [ddr, cache] = nodes();
    let f = Memory::start(&h, &mut rsc, ddr, cache);
    hw::testing::assert_send(&f);
    println!("start {}", size_of_val(&f));
    let mut m = hw::hal::block_on(f, || {}).unwrap();
    let f = m.set(&h, &mut rsc, Some(1), Some(1));
    hw::testing::assert_send(&f);
    println!("set {}", size_of_val(&f));
}
#[test]
fn a_node_needs_an_address() {
    let f = Bcm {
        unit: 1000,
        width: 1,
        vcd: 0,
    };
    assert_eq!(Node::new(0, &f), None);
    assert!(Node::new(1, &f).is_some());
}
proptest! {
    /// Without a remainder a vote turns back into its clock, and any vote
    /// fits the command.
    #[test]
    fn votes(step in 0u32..0x4000, unit in 1u32..4000, width in 1u16..64, any: u32) {
        let f = Bcm { unit: unit * 1000, width, vcd: 0 };
        let n = Node::new(1, &f).unwrap();
        if (step * unit).is_multiple_of(u32::from(width)) {
            let khz = step * unit / u32::from(width);
            prop_assert_eq!(n.vote(khz), Vote { x: 0, y: step.into() });
        }
        let v = n.vote(any);
        let exact = u128::from(any) * u128::from(width) / u128::from(unit);
        prop_assert_eq!(u128::from(v.y), exact);
        let sent = Vote::decode(v.arbitrated());
        prop_assert_eq!(sent, Vote { x: 0, y: v.y.min(MAX.into()) });
    }
}

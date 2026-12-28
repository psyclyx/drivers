//! Tables, routing, aggregation, batching, arbiters and recovery.
use cmd_db::Db;
use hw::Kind;
use interconnect::{Bandwidth, Path};
use proptest::prelude::*;
use qcom_icc_rpmh::{
    Arbiter, Arbitrated, Direct, Error, Fault, Invalid, Noc, Scope, State, Unsupported, Voter,
    canoe::{BCMS, NODES},
    id, qos,
    topology::{Kind as Format, Route, node},
};
use qcom_icc_rpmh_model::{RESET, Window, address, database, factors};
use rpmh::{
    PAYLOAD, Set,
    bcm::{COMMIT, VALID, Vote},
    crm::{Client, Resource},
};
use rpmh_model::{Crm, Model};
use sim::{DMA_BASE, FlatRegs, Sim};

type Bus = Sim<FlatRegs>;
fn sim() -> Bus {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
fn run<T>(s: &Bus, f: impl Future<Output = T>) -> T {
    s.run_within(hw::time::ms(10), f).expect("stalled")
}
/// A started controller whose boot votes are gone.
fn world(paths: &[(u16, u16, Scope)]) -> (Bus, Direct<8>, Model) {
    let (s, mut b) = (sim(), Model::default());
    let mut c = Direct::new(Voter::Apps);
    for (i, (from, to, scope)) in paths.iter().enumerate() {
        c.bind(i, *from, *to, *scope).unwrap();
    }
    let t = database(&[], None);
    run(&s, c.start(&mut b, &s, &Db::new(t.as_slice()).unwrap())).unwrap();
    run(&s, c.sync(&mut b, &s)).unwrap();
    (s, c, b)
}
fn active(b: &Model, name: &str) -> Option<Vote> {
    b.active(address(name)).map(Vote::decode)
}
const GPU: (u16, u16, Scope) = (id::MASTER_GFX3D, id::SLAVE_EBI1, Scope::ACTIVE);

#[test]
fn fabric() {
    assert!(id::ALL.windows(2).all(|w| w[0] < w[1]));
    let ports = NODES.iter().filter_map(|n| n.qos);
    assert_eq!(ports.clone().count(), 38);
    assert_eq!(ports.clone().filter(|q| q.ports.len() == 2).count(), 9);
    assert!(
        ports
            .flat_map(|q| q.ports)
            .all(|p| p % 0x1000 == 0 && *p < 339 * 0x1000)
    );
    // The first group belongs to the processors. Managers of one voter have
    // different names, and only that voter holds boot votes.
    let ranges = [(0, 21), (21, 6), (27, 6), (33, 6), (39, 6), (45, 5)]
        .into_iter()
        .chain((0..9).map(|i| (50 + 5 * i, 5)));
    let mut seen = 0;
    for (first, n) in ranges {
        assert_eq!(first, seen);
        seen += n;
        let own = &BCMS[first..seen];
        for (i, b) in own.iter().enumerate() {
            assert!(!own[..i].iter().any(|o| o.name == b.name));
            assert!(first == 0 || !b.keepalive && b.proxy.is_empty());
            assert!(first == 0 || b.members.iter().all(|m| !NODES[usize::from(*m)].boot));
            for m in b.members {
                let other = BCMS.iter().enumerate();
                let mut other = other.filter(|(j, _)| !(first..seen).contains(j));
                assert!(!other.any(|(_, o)| o.members.contains(m)), "shared node");
            }
        }
    }
    assert_eq!(seen, BCMS.len());
}
#[test]
fn routes() {
    let r = Route::find(id::MASTER_QUP_1, id::SLAVE_EBI1).unwrap();
    let want = [
        id::MASTER_LLCC,
        id::MASTER_A1NOC_SNOC,
        id::MASTER_SNOC_SF_MEM_NOC,
        id::MASTER_QUP_1,
        id::SLAVE_EBI1,
        id::SLAVE_A1NOC_SNOC,
        id::SLAVE_LLCC,
        id::SLAVE_SNOC_GEM_NOC_SF,
    ];
    let mut want = want.to_vec();
    want.sort_unstable();
    let got: Vec<_> = r.nodes().collect();
    assert_eq!(got, want);
    let one = Route::find(id::SLAVE_EBI1, id::SLAVE_EBI1).unwrap();
    assert_eq!(one.nodes().count(), 1);
    assert_eq!(
        Route::find(id::SLAVE_EBI1, id::MASTER_QUP_1),
        Err(Error::Invalid(Invalid::Route))
    );
    assert_eq!(
        Route::find(9999, id::SLAVE_EBI1),
        Err(Error::Invalid(Invalid::Node(9999)))
    );
    assert_eq!(node(id::MASTER_GFX3D).unwrap().noc, Noc::Gem);
}
#[test]
fn boot_votes_until_sync() {
    let (s, mut b) = (sim(), Model::default());
    let mut c = Direct::<2>::new(Voter::Apps);
    let t = database(&[], None);
    let db = Db::new(t.as_slice()).unwrap();
    assert_eq!(
        run(&s, c.sync(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    run(&s, c.start(&mut b, &s, &db)).unwrap();
    // 2^31 - 1 kB/s on 4 channels of 4 bytes, in units of 400 MB/s.
    assert_eq!(active(&b, "MC0"), Some(Vote { x: 1342, y: 5368 }));
    for n in ["SH0", "SN0", "MM0", "SN4", "QUP0", "QUP4"] {
        assert!(active(&b, n).unwrap().y > 1000, "{n}");
    }
    assert_eq!(active(&b, "CN0"), Some(Vote { x: 0, y: 1 }));
    assert_eq!(active(&b, "CE0"), None, "boot loader vote stays");
    run(&s, c.sync(&mut b, &s)).unwrap();
    let least = Vote { x: 1, y: 1 };
    for n in ["MC0", "SH0", "SN0"] {
        assert_eq!(active(&b, n), Some(least), "{n}");
        assert_eq!(b.kept(Set::Wake, address(n)).map(Vote::decode), Some(least));
        assert_eq!(b.kept(Set::Sleep, address(n)).map(|v| v & VALID), Some(0));
    }
    assert_eq!(active(&b, "QUP0"), Some(Vote::default()));
    assert_eq!(
        b.kept(Set::Sleep, address("QUP0")),
        None,
        "same in all sets"
    );
}
#[test]
fn paths_add_up() {
    let (s, mut c, mut b) = world(&[
        GPU,
        (
            id::MASTER_APPSS_PROC,
            id::SLAVE_EBI1,
            Scope::ALWAYS.performance(),
        ),
    ]);
    run(
        &s,
        c.set(&mut b, &s, 0, Bandwidth::kbps(8_000_000, 12_000_000)),
    )
    .unwrap();
    // Memory is 4 bytes wide on 4 channels, and one unit is 400 MB/s.
    assert_eq!(active(&b, "MC0"), Some(Vote { x: 5, y: 30 }));
    assert_eq!(active(&b, "SH1"), Some(Vote { x: 0, y: 1 }));
    assert_eq!(active(&b, "ACV"), Some(Vote::default()));
    run(&s, c.set(&mut b, &s, 1, Bandwidth::kbps(8_000_000, 1_000))).unwrap();
    assert_eq!(active(&b, "MC0"), Some(Vote { x: 10, y: 30 }));
    assert_eq!(active(&b, "ACV"), Some(Vote { x: 0, y: 2 }));
    let asleep = b.kept(Set::Sleep, address("MC0")).map(Vote::decode);
    assert_eq!(asleep, Some(Vote { x: 5, y: 1 }), "only the processors");
    let sent = b.sent.len();
    run(&s, c.set(&mut b, &s, 1, Bandwidth::kbps(8_000_000, 1_000))).unwrap();
    assert_eq!(b.sent.len(), sent, "nothing changed");
    assert_eq!(c.requested(1), Ok(Bandwidth::kbps(8_000_000, 1_000)));
    let huge = Bandwidth {
        average: u64::MAX,
        peak: 0,
    };
    assert_eq!(
        run(&s, c.set(&mut b, &s, 0, huge)),
        Err(Error::Invalid(Invalid::Rate))
    );
}
#[test]
fn slots() {
    let (s, mut c, mut b) = world(&[GPU]);
    let some = Bandwidth::kbps(1, 1);
    let bad = |i| Err(Error::Invalid(Invalid::Slot(i)));
    assert_eq!(run(&s, c.set(&mut b, &s, 1, some)), bad(1));
    assert_eq!(run(&s, c.set(&mut b, &s, 8, some)), bad(8));
    assert_eq!(
        run(&s, c.set_all(&mut b, &s, [0, 0], [some; 2])),
        bad(0),
        "one slot twice"
    );
    run(&s, c.port(0).request(&mut b, &s, some)).unwrap();
    assert_eq!(
        c.bind(0, GPU.0, GPU.1, Scope::ALWAYS),
        Err(Error::Invalid(Invalid::Busy(0)))
    );
    assert_eq!(
        c.bind(
            1,
            id::MASTER_MDP_DISP_CRM_HW_0,
            id::SLAVE_EBI1_DISP_CRM_HW_0,
            Scope::ALWAYS
        ),
        Err(Error::Invalid(Invalid::Voter))
    );
    c.bind(1, id::MASTER_SDCC_2, id::SLAVE_EBI1, Scope::ALWAYS)
        .unwrap();
    let before = b.sent.len();
    run(
        &s,
        c.group([0, 1]).request(&mut b, &s, [Bandwidth::ZERO, some]),
    )
    .unwrap();
    let batches = b.sent[before..].iter().filter(|r| r.set == Set::Active);
    assert_eq!(batches.count(), 1, "one step for both");
}
#[test]
fn database_decides() {
    let (s, mut b) = (sim(), Model::default());
    let mut start = |missing: &[&str], domain| {
        let t = database(missing, domain);
        let mut c = Direct::<1>::new(Voter::Apps);
        run(&s, c.start(&mut b, &s, &Db::new(t.as_slice()).unwrap()))
    };
    assert_eq!(
        start(&["SN3"], None),
        Err(Error::Unsupported(Unsupported::Absent("SN3")))
    );
    assert_eq!(
        start(&[], Some(3)),
        Err(Error::Unsupported(Unsupported::Domain(3)))
    );
    assert_eq!(b.sent.len(), 0);
}
#[test]
fn camera_votes_only_for_later() {
    let (s, mut bus) = (sim(), Model::default());
    bus.autonomous = true;
    let mut c = Direct::<1>::new(Voter::Camera1);
    let t = database(&[], None);
    run(&s, c.start(&mut bus, &s, &Db::new(t.as_slice()).unwrap())).unwrap();
    c.bind(
        0,
        id::MASTER_CAMNOC_HF_CAM_IFE_1,
        id::SLAVE_EBI1_CAM_IFE_1,
        Scope::ALWAYS,
    )
    .unwrap();
    run(&s, c.set(&mut bus, &s, 0, Bandwidth::kbps(1_000_000, 0))).unwrap();
    assert!(!bus.sent.is_empty() && bus.sent.iter().all(|r| r.set != Set::Active));
    let vote = |set| bus.kept(set, address("MM0"));
    assert!(vote(Set::Wake).unwrap() & VALID != 0);
    assert_eq!(vote(Set::Wake), vote(Set::Sleep), "sent although equal");
}
#[test]
fn failure_and_restore() {
    let (s, mut c, mut b) = world(&[GPU]);
    let some = Bandwidth::kbps(4_000_000, 4_000_000);
    run(&s, c.set(&mut b, &s, 0, some)).unwrap();
    let good = active(&b, "MC0");
    // Each request of the change in turn.
    for at in 0..3 {
        b.fail = Some((b.sent.len() + at, Kind::Timeout));
        assert_eq!(
            run(&s, c.set(&mut b, &s, 0, Bandwidth::ZERO)),
            Err(Error::Device(Fault::Vote(Kind::Timeout)))
        );
        assert_eq!(c.state(), State::Failed);
        assert_eq!(
            run(&s, c.set(&mut b, &s, 0, some)),
            Err(Error::Invalid(Invalid::State))
        );
        run(&s, c.restore(&mut b, &s)).unwrap();
        assert_eq!(active(&b, "MC0"), good);
        assert_eq!(b.kept(Set::Wake, address("MC0")).map(Vote::decode), good);
        assert_eq!(c.requested(0), Ok(some));
    }
}
#[test]
fn arbiters() {
    let s = sim();
    let t = database(&[], None);
    let db = Db::new(t.as_slice()).unwrap();
    assert!(Arbitrated::<1>::new(Arbiter::Display(9)).is_err());
    let mut crm = Crm::default();
    let mut c = Arbitrated::<2>::new(Arbiter::Display(4)).unwrap();
    c.start(&s, &db).unwrap();
    let busy = Scope::state(1).unwrap();
    c.bind(
        0,
        id::MASTER_MDP_DISP_CRM_HW_4,
        id::SLAVE_EBI1_DISP_CRM_HW_4,
        busy,
    )
    .unwrap();
    let bw = Bandwidth::kbps(8_000_000, 8_000_000);
    run(&s, c.port(0).request(&mut crm, &s, bw)).unwrap();
    assert_eq!(crm.votes.len(), 2 * 5, "both states of every manager");
    for v in &crm.votes {
        assert_eq!(v.client, Client::Hardware(4));
        assert_eq!(v.resource, Resource::PassThrough);
        assert_eq!(v.data & (COMMIT | VALID), COMMIT | VALID);
        assert!(v.state == 1 || Vote::decode(v.data) == Vote::default());
    }
    let mc = crm.votes.iter().find(|v| v.index == 0 && v.state == 1);
    assert_eq!(Vote::decode(mc.unwrap().data), Vote { x: 5, y: 20 });
    assert_eq!(crm.applied, [0; 0], "left to the owner of the client");

    // A smaller vote touches the busy state only, and can fail.
    crm.votes.clear();
    crm.fail = Some((1, Kind::Timeout));
    let half = Bandwidth::kbps(4_000_000, 4_000_000);
    assert!(run(&s, c.set(&mut crm, &s, 0, half)).is_err());
    assert!(crm.votes.iter().all(|v| v.state == 1));
    assert_eq!(c.state(), State::Failed);
    run(&s, c.restore(&mut crm, &s)).unwrap();
    let last = crm.votes.iter().rfind(|v| v.index == 0 && v.state == 1);
    assert_eq!(Vote::decode(last.unwrap().data), Vote { x: 5, y: 20 });

    let mut sw = Arbitrated::<1>::new(Arbiter::DisplaySoftware).unwrap();
    sw.start(&s, &db).unwrap();
    sw.bind(
        0,
        id::MASTER_MDP_DISP_CRM_SW_0,
        id::SLAVE_EBI1_DISP_CRM_SW_0,
        Scope::ALWAYS,
    )
    .unwrap();
    crm.votes.clear();
    run(&s, sw.set(&mut crm, &s, 0, bw)).unwrap();
    assert_eq!(crm.votes.len(), 5);
    assert!(
        crm.votes
            .iter()
            .all(|v| v.client == Client::Software(1) && v.state == 0)
    );
}
#[test]
fn quality_of_service() {
    let (s, mut c, mut b) = world(&[]);
    assert_eq!(active(&b, "CE0"), None);
    run(&s, c.hold(&mut b, &s, Some(Noc::Aggregate))).unwrap();
    assert_eq!(active(&b, "CE0"), Some(Vote { x: 1, y: 1 }));
    let window = Sim::new(Window::new(0x4_2400, false), DMA_BASE);
    assert_eq!(qos::apply(&window.mmio(), Noc::Aggregate), Err(Error::Gone));
    window.with_device(|d, _| d.powered = true);
    let ports = qos::apply(&window.mmio(), Noc::Aggregate).unwrap();
    window.with_device(|d, _| {
        assert_eq!(d.written().len(), ports);
        let clear = !(1 << 24 | 0x7 << 4 | 1 << 3);
        // qxm_crypto: priority 2, urgent, fixed.
        assert_eq!(d.get(0x3_6008), RESET & clear | 1 << 24 | 2 << 4 | 1 << 3);
        d.stuck = Some(0x3_6008);
    });
    let config = node(id::MASTER_CRYPTO).unwrap().qos.unwrap();
    assert_eq!(config.ports, [0x3_6000]);
    run(&s, c.hold(&mut b, &s, None)).unwrap();
    assert_eq!(active(&b, "CE0"), Some(Vote::default()));
    let window = Sim::new(Window::new(0x4_2400, true), DMA_BASE);
    window.with_device(|d, _| d.stuck = Some(0x3_6008));
    assert_eq!(
        qos::apply(&window.mmio(), Noc::Aggregate),
        Err(Error::Device(Fault::Readback(0x3_6008)))
    );
}
proptest! {
    /// Whatever the clients do, the hardware ends up with the votes a
    /// direct evaluation gives, and every request is well formed.
    #[test]
    fn clients(ops in prop::collection::vec((0usize..4, 0u32..20_000_000, 0u32..20_000_000), 0..40)) {
        let paths = [
            GPU,
            (id::MASTER_APPSS_PROC, id::SLAVE_EBI1, Scope::ALWAYS),
            (id::MASTER_QUP_1, id::SLAVE_EBI1, Scope::ALWAYS),
            (id::MASTER_MDP, id::SLAVE_EBI1, Scope::ACTIVE),
        ];
        let (s, mut c, mut b) = world(&paths);
        let mut want = [(0u64, 0u64); 4];
        for (i, avg, peak) in ops {
            run(&s, c.set(&mut b, &s, i, Bandwidth::kbps(avg, peak))).unwrap();
            want[i] = (avg.into(), peak.into());
        }
        let routes = paths.map(|p| Route::find(p.0, p.1).unwrap());
        let up = |v: u64, by: u64| if v == 0 { 0 } else { (v / by).max(1) };
        for m in BCMS[..21].iter().filter(|m| b.active(address(m.name)).is_some()) {
            let Format::Rate(by) = m.kind else { continue };
            let (unit, width, _) = factors(m.name);
            let (mut x, mut y) = (0, 0);
            for &i in m.members {
                let n = &NODES[usize::from(i)];
                let on = (0..4).filter(|k| routes[*k].has(i));
                let sum: u64 = on.clone().map(|k| want[k].0).sum();
                let top = on.map(|k| want[k].1).max().unwrap_or(0);
                let (w, ch) = (u64::from(n.width), u64::from(n.channels));
                x = x.max(up(sum * u64::from(width), w * ch));
                y = y.max(up(top * u64::from(width), w));
            }
            let end = |v: u64| up(v * u64::from(by), unit.into()).min(0x3fff);
            let mut v = Vote { x: end(x), y: end(y) };
            if m.keepalive && v == Vote::default() {
                v = Vote { x: 1, y: 1 };
            }
            prop_assert_eq!(active(&b, m.name), Some(v), "{}", m.name);
        }
        let domain = |addr| BCMS.iter().find(|m| address(m.name) == addr).map(|m| factors(m.name).2);
        for r in &b.sent {
            prop_assert!(r.commands.len() <= PAYLOAD);
            for (i, k) in r.commands.iter().enumerate() {
                let next = r.commands.get(i + 1);
                let last = next.is_none_or(|n| domain(n.addr) != domain(k.addr));
                prop_assert_eq!(k.data & COMMIT != 0, last);
            }
            prop_assert!(r.commands.windows(2).all(|w| domain(w[0].addr) <= domain(w[1].addr)));
        }
    }
}
/// The idle and the busy state of a display block change in one request.
#[test]
fn display_states_together() {
    let s = sim();
    let t = database(&[], None);
    let mut crm = Crm::default();
    let mut c = Arbitrated::<2>::new(Arbiter::Display(1)).unwrap();
    c.start(&s, &Db::new(t.as_slice()).unwrap()).unwrap();
    for slot in 0..2u8 {
        c.bind(
            slot.into(),
            id::MASTER_MDP_DISP_CRM_HW_1,
            id::SLAVE_EBI1_DISP_CRM_HW_1,
            Scope::state(slot).unwrap(),
        )
        .unwrap();
    }
    let bw = Bandwidth::kbps(8_000_000, 8_000_000);
    let mut pair = c.group([0, 1]);
    let both = pair.request(&mut crm, &s, [Bandwidth::ZERO, bw]);
    run(&s, both).unwrap();
    assert_eq!(crm.votes.len(), 2 * 5);
    let empty = |v: &rpmh::crm::Vote| Vote::decode(v.data) == Vote::default();
    assert!(crm.votes.iter().all(|v| v.state == 1 || empty(v)));
    assert!(crm.votes.iter().any(|v| v.state == 1 && !empty(v)));
    crm.votes.clear();
    run(&s, c.group([0, 1]).request(&mut crm, &s, [bw, bw])).unwrap();
    assert!(!crm.votes.is_empty() && crm.votes.iter().all(|v| v.state == 0));
    let mut same = c.group([1, 1]);
    let twice = same.request(&mut crm, &s, [bw, bw]);
    assert!(run(&s, twice).is_err());
}

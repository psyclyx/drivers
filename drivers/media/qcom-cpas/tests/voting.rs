//! External vote publication and rollback.
use qcom_cpas::{Bandwidth, Clock, History, Invalid, Merge, Node, Path, Policy, Votes};

const EXACT: Policy = Policy {
    clock: None,
    camera: 0,
    average: 0,
    peak: 0,
    fallback: 0,
};
const fn leaf(client: u8, parent: u8) -> Node {
    Node::Leaf {
        client,
        parent,
        factor: 0,
    }
}
const fn port(peak: bool) -> Node {
    Node::Port {
        merge: Merge::Sum,
        factor: 1,
        peak,
    }
}
const fn path(node: u8, camera: u64, average: u64, peak: u64) -> Path {
    Path {
        node,
        rate: Bandwidth {
            camera,
            average,
            peak,
        },
    }
}

#[test]
fn branch_and_root_memory_sum_preserve_client_independence() {
    let nodes = [
        leaf(0, 3),
        leaf(1, 3),
        leaf(0, 4),
        Node::Branch {
            parent: 5,
            merge: Merge::Interleave,
            factor: 2,
        },
        port(false),
        port(true),
    ];
    let mut v = Votes::new(nodes, EXACT).unwrap();
    let a = [path(0, 101, 20, 45), path(0, 10, 40, 42), path(2, 0, 17, 1)];
    v.change(0, Some(2), &a).unwrap().commit();
    let rates = v.plan().ports().collect::<Vec<_>>();
    assert_eq!(
        rates,
        [(4, path(4, 17, 17, 0).rate), (5, path(5, 55, 60, 87).rate)]
    );
    v.change(1, Some(3), &[path(1, 11, 0, 18)])
        .unwrap()
        .commit();
    assert_eq!(v.plan().clients(), 3);
    assert_eq!(v.plan().level(), 3);
    assert_eq!(
        v.plan().ports().last(),
        Some((5, path(5, 60, 71, 105).rate))
    );
    let before = *v.plan();
    {
        let proposed = v.change(0, None, &[]).unwrap();
        assert_eq!(proposed.before(), &before);
        assert_eq!(proposed.after().clients(), 2);
        assert_eq!(
            proposed.after().ports().last(),
            Some((5, path(5, 5, 11, 18).rate))
        );
        // External vote failed, caller rolls back already applied resources.
    }
    assert_eq!(*v.plan(), before);
    v.change(1, None, &[]).unwrap().commit();
    assert_eq!(v.plan().level(), 2);
    assert_eq!(v.plan().ports().collect::<Vec<_>>(), rates);
    v.change(0, None, &[]).unwrap().commit();
    assert_eq!(v.plan().level(), 0);
    assert!(v.plan().ports().all(|(_, p)| p == Bandwidth::ZERO));
}
#[test]
fn direct_camera_clock_uses_max_marked_rate_and_rounds_up() {
    let nodes = [
        Node::Leaf {
            client: 0,
            parent: 2,
            factor: 3,
        },
        Node::Leaf {
            client: 1,
            parent: 2,
            factor: 1,
        },
        port(true),
    ];
    let clock = Clock {
        width: 16,
        margin: 25,
        minimum: 240,
    };
    let mut v = Votes::new(
        nodes,
        Policy {
            clock: Some(clock),
            fallback: 1,
            ..EXACT
        },
    )
    .unwrap();
    assert_eq!(v.plan().clock(), Some(0));
    v.change(0, Some(1), &[]).unwrap().commit();
    assert_eq!(v.plan().clock(), Some(15));
    v.change(0, Some(1), &[path(0, 101, 0, 121)])
        .unwrap()
        .commit();
    assert_eq!(v.plan().clock(), Some(24));
    v.change(1, Some(2), &[path(1, 203, 0, 211)])
        .unwrap()
        .commit();
    assert_eq!(v.plan().clock(), Some(24));
    assert_eq!(
        v.plan().ports().next().unwrap().1,
        path(0, 0, 304, 332).rate
    );
    v.change(1, Some(1), &[path(1, 207, 0, 211)])
        .unwrap()
        .commit();
    assert_eq!(v.plan().clock(), Some(25));
}
#[test]
fn external_interconnect_minimum_and_idle_floor() {
    let mut v = Votes::new([leaf(63, 1), port(true)], Policy::LINUX).unwrap();
    v.change(63, Some(1), &[]).unwrap().commit();
    assert_eq!(v.plan().clients(), 1 << 63);
    assert_eq!(
        v.plan().ports().next().unwrap().1,
        path(1, 3_000_000_000, 2_097_152, 0).rate
    );
    v.change(63, Some(2), &[path(0, 0, 4_000_000, 1)])
        .unwrap()
        .commit();
    assert_eq!(
        v.plan().ports().next().unwrap().1,
        path(1, 3_000_000_000, 4_000_000, 2_097_152).rate
    );
    v.change(63, None, &[]).unwrap().commit();
    assert_eq!(v.plan().ports().next().unwrap().1, Bandwidth::ZERO);
}
#[test]
fn topology_rejects_cycles_unbound_ports_missing_parents_and_bad_width() {
    assert!(Votes::new([], EXACT).is_err());
    assert!(Votes::new([leaf(1, 0), port(true)], EXACT).is_err());
    assert!(Votes::new([leaf(1, 2), port(true)], EXACT).is_err());
    assert!(Votes::new([leaf(1, 1), leaf(2, 2), port(true)], EXACT).is_err());
    assert!(Votes::new([leaf(1, 1), port(false), port(true)], EXACT).is_err());
    assert!(Votes::new([leaf(64, 1), port(true)], EXACT).is_err());
    assert!(
        Votes::new(
            [leaf(1, 1), port(true)],
            Policy {
                clock: Some(Clock {
                    width: 0,
                    margin: 25,
                    minimum: 0
                }),
                ..EXACT
            }
        )
        .is_err()
    );
}
#[test]
fn overflows_and_foreign_requests_never_publish_a_partial_update() {
    let mut v = Votes::new([leaf(0, 2), leaf(1, 2), port(true)], EXACT).unwrap();
    v.change(0, Some(1), &[path(0, u64::MAX, 1, 1)])
        .unwrap()
        .commit();
    let before = *v.plan();
    for (client, level, paths, e) in [
        (1, Some(3), vec![path(1, 1, 1, 1)], Invalid::Overflow),
        (
            0,
            Some(2),
            vec![path(0, 1, 0, 1), path(0, 0, 0, u64::MAX)],
            Invalid::Overflow,
        ),
        (1, Some(3), vec![path(0, 0, 0, 2)], Invalid::Path(0)),
        (1, Some(1), vec![path(2, 0, 0, 2)], Invalid::Path(2)),
        (0, Some(1), vec![path(255, 0, 0, 0)], Invalid::Path(255)),
        (64, None, vec![], Invalid::Client(64)),
        (2, None, vec![], Invalid::Client(2)),
        (1, None, vec![], Invalid::Inactive),
        (0, None, vec![path(0, 0, 0, 1)], Invalid::Inactive),
    ] {
        assert_eq!(v.change(client, level, &paths).err(), Some(e.into()));
        assert_eq!(*v.plan(), before);
    }
    let mut v = Votes::new(
        [
            Node::Leaf {
                client: 0,
                parent: 1,
                factor: 2,
            },
            port(false),
        ],
        Policy {
            clock: Some(Clock {
                width: 8,
                margin: 0,
                minimum: 0,
            }),
            ..EXACT
        },
    )
    .unwrap();
    assert_eq!(
        v.change(0, Some(2), &[path(0, u64::MAX, 0, 0)]).err(),
        Some(Invalid::Overflow.into())
    );
    assert_eq!(v.plan().clients(), 0);
}
#[test]
fn delay_reduction_preserves_all_rates_in_the_heaviest_request() {
    let mut h = History::<2, 3>::new().unwrap();
    let a = [path(0, 10, 5, 1).rate, path(1, 0, 15, 2).rate];
    let b = [path(0, 20, 50, 3).rate, Bandwidth::ZERO];
    assert_eq!(h.push(a, true).unwrap(), &a);
    assert_eq!(h.push(b, false).unwrap(), &a);
    assert_eq!(
        h.push([path(0, u64::MAX, 0, 0).rate; 2], true),
        Err(Invalid::Overflow.into())
    );
    assert_eq!(h.push(b, false).unwrap(), &a);
    assert_eq!(h.push(b, false).unwrap(), &b);
    assert_eq!(
        h.push([Bandwidth::ZERO; 2], true).unwrap(),
        &[Bandwidth::ZERO; 2]
    );
    assert!(History::<2, 0>::new().is_err());
    assert!(History::<0, 2>::new().is_err());
}

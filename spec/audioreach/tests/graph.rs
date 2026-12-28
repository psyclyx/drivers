//! Graph descriptions, checked by an independent reader of the open
//! command.
use audioreach::{
    Command, Error,
    graph::{
        Capability, Connection, Container, Direction, Module, Open, Performance, Position,
        Scenario, SubGraph,
    },
    param::id,
};
use proptest::prelude::*;
const STREAM: [Module; 2] = [
    Module {
        module: id::WR_SHARED_MEM_EP,
        instance: 0x6001,
        inputs: 0,
        outputs: 1,
    },
    Module {
        module: id::PCM_DEC,
        instance: 0x6002,
        inputs: 1,
        outputs: 1,
    },
];
const SINK: [Module; 1] = [Module {
    module: id::I2S_SINK,
    instance: 0x6003,
    inputs: 1,
    outputs: 0,
}];
const fn container(id: u32, modules: &[Module], capability: Capability) -> Container<'_> {
    Container {
        id,
        capability,
        position: Position::Stream,
        stack: 8192,
        domain: 2,
        modules,
    }
}
const fn playback<'a>(id: u32, containers: &'a [Container<'a>]) -> SubGraph<'a> {
    SubGraph {
        id,
        performance: Performance::LowLatency,
        direction: Direction::Rx,
        scenario: Scenario::Playback,
        containers,
    }
}
const LINKS: [Connection; 2] = [
    Connection {
        from: (0x6001, 1),
        to: (0x6002, 2),
    },
    Connection {
        from: (0x6002, 1),
        to: (0x6003, 2),
    },
];
/// Split the payload into its parameters.
fn parameters(b: &[u8]) -> Vec<(u32, Vec<u32>)> {
    let w: Vec<u32> = b
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| u32::from_le_bytes(*c))
        .collect();
    assert_eq!(w[..3], [0; 3]);
    assert_eq!(w[3] as usize, b.len() - 16);
    let mut out = Vec::new();
    let mut at = 4;
    while at < w.len() {
        assert_eq!((w[at], w[at + 3]), (1, 0));
        assert!(w[at + 2].is_multiple_of(8) && at.is_multiple_of(2));
        let n = w[at + 2] as usize / 4;
        out.push((w[at + 1], w[at + 4..at + 4 + n].to_vec()));
        at += 4 + n;
    }
    assert_eq!(at, w.len());
    out
}
fn encode(open: &Open<'_>) -> Result<Vec<u8>, Error> {
    let mut out = vec![0; 8192];
    let e = open.encode(&mut out)?;
    assert_eq!((e.destination, e.opcode), (1, 0x0100_1000));
    out.truncate(e.len);
    Ok(out)
}
#[test]
fn speaker_playback() {
    let stream = [container(0x5001, &STREAM, Capability::Processing)];
    let device = [container(0x5002, &SINK, Capability::Endpoint)];
    let graphs = [playback(0x4001, &stream), playback(0x4002, &device)];
    let open = Open {
        sub_graphs: &graphs,
        connections: &LINKS,
    };
    assert_eq!(open.find(id::I2S_SINK).unwrap().instance, 0x6003);
    let p = parameters(&encode(&open).unwrap());
    let ids: Vec<u32> = p.iter().map(|(id, _)| *id).collect();
    assert_eq!(
        ids,
        [
            0x0800_1001,
            0x0800_1000,
            0x0800_1002,
            0x0800_1003,
            0x0800_1004
        ]
    );
    let sg = &p[0].1;
    assert_eq!(
        sg[..12],
        [
            2,
            0x4001,
            3,
            0x0800_100e,
            4,
            2,
            0x0800_100f,
            4,
            2,
            0x0800_1010,
            4,
            1
        ]
    );
    let cont = &p[1].1;
    assert_eq!(
        cont[..16],
        [
            2,
            0x5001,
            4,
            0x0800_1011,
            8,
            1,
            1,
            0x0800_1012,
            4,
            1,
            0x0800_1013,
            4,
            8192,
            0x0800_1014,
            4,
            2
        ]
    );
    assert_eq!(
        p[2].1,
        [
            2,
            0x4001,
            0x5001,
            2,
            id::WR_SHARED_MEM_EP,
            0x6001,
            id::PCM_DEC,
            0x6002,
            0x4002,
            0x5002,
            1,
            id::I2S_SINK,
            0x6003,
            0
        ]
    );
    assert_eq!(p[3].1[..7], [3, 0x6001, 1, 0x0800_1015, 8, 0, 1]);
    assert_eq!(p[4].1, [2, 0x6001, 1, 0x6002, 2, 0x6002, 1, 0x6003, 2, 0]);
}
#[test]
fn rejects_ambiguous_graphs() {
    let one = [container(0x5001, &STREAM, Capability::Processing)];
    let graph = [playback(0x4001, &one)];
    let check = |sub_graphs: &[SubGraph<'_>], connections: &[Connection]| {
        encode(&Open {
            sub_graphs,
            connections,
        })
        .map(|_| ())
    };
    assert_eq!(check(&graph, &[]), Ok(()));
    // The second link ends in a graph that is already open.
    assert_eq!(check(&graph, &LINKS), Ok(()));
    assert_eq!(check(&[], &[]), Err(Error::Range));
    assert_eq!(check(&[playback(1, &[])], &[]), Err(Error::Range));
    let empty = [container(1, &[], Capability::Codec)];
    assert_eq!(check(&[playback(1, &empty)], &[]), Err(Error::Range));
    assert_eq!(check(&[playback(0, &one)], &[]), Err(Error::Identifier));
    let twice = [playback(1, &one), playback(2, &one)];
    assert_eq!(check(&twice, &[]), Err(Error::Identifier));
    for bad in [
        Connection {
            from: (0x7001, 1),
            to: (0x7002, 2),
        },
        Connection {
            from: (0x6001, 0),
            to: (0x6002, 2),
        },
        Connection {
            from: (0, 1),
            to: (0x6002, 2),
        },
    ] {
        assert_eq!(check(&graph, &[bad]), Err(Error::Connection));
    }
}
proptest! {
    #[test]
    fn any_shape_keeps_its_modules(shape in prop::collection::vec(prop::collection::vec(1usize..5, 1..4), 1..4)) {
        let mut next = 1u32;
        let mut fresh = || { next += 1; next };
        let modules: Vec<Vec<Vec<Module>>> = shape.iter().map(|g| g.iter().map(|&n| (0..n).map(|_| Module {
            module: 0x0700_1002, instance: fresh(), inputs: 1, outputs: 1,
        }).collect()).collect()).collect();
        let containers: Vec<Vec<Container<'_>>> = modules.iter().map(|g| g.iter()
            .map(|m| container(fresh(), m, Capability::Processing)).collect()).collect();
        let graphs: Vec<SubGraph<'_>> = containers.iter().map(|c| playback(fresh(), c)).collect();
        let open = Open { sub_graphs: &graphs, connections: &[] };
        let bytes = encode(&open).unwrap();
        let p = parameters(&bytes);
        let total: usize = shape.iter().flatten().sum();
        prop_assert_eq!(p[3].1[0] as usize, total);
        prop_assert_eq!(p[0].1[0] as usize, shape.len());
        // Walk the module list and recover every instance in order.
        let list = &p[2].1;
        let (mut at, mut seen) = (1, Vec::new());
        for _ in 0..list[0] {
            let n = list[at + 2] as usize;
            seen.extend((0..n).map(|i| list[at + 4 + 2 * i]));
            at += 3 + 2 * n;
        }
        prop_assert_eq!(seen, open.modules().map(|m| m.instance).collect::<Vec<_>>());
        for n in [0, 16, bytes.len() / 2, bytes.len() - 1] {
            prop_assert_eq!(open.encode(&mut vec![0; n]), Err(Error::Space));
        }
    }
}

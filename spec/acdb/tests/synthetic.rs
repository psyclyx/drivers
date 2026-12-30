//! A small file with every table, and damaged copies of it.
use acdb::{Database, Error, Key, Param};
use proptest::prelude::*;

fn words(w: &[u32]) -> Vec<u8> {
    w.iter().flat_map(|w| w.to_le_bytes()).collect()
}
fn key(id: u32, value: u32) -> Key {
    Key { id, value }
}
/// Payloads with their sizes, and where each begins.
#[derive(Default)]
struct Pool(Vec<u8>);
impl Pool {
    fn add(&mut self, data: &[u8]) -> u32 {
        let at = self.0.len() as u32;
        self.0.extend((data.len() as u32).to_le_bytes());
        self.0.extend(data);
        at
    }
}
fn file() -> Vec<u8> {
    let mut pool = Pool::default();
    // Two sub-graphs, the first of which feeds the second.
    let list = pool.add(&words(&[2, 0x10, 1, 0x20, 0x20, 0]));
    let one = |id: u32, instance: u32| {
        let spf = [1, 0x0800_1002, 4, instance, 0];
        [&[id, 32, 4, 0xd0][..], &[20], &spf].concat()
    };
    let properties = pool.add(&words(
        &[&[2][..], &one(0x10, 0x4001), &one(0x20, 0x4002)].concat(),
    ));
    let link = pool.add(&words(&[1, 0x4001, 1, 0x4002, 2]));
    let [loud, quiet, usual] = [9, 1, 5].map(|v| pool.add(&words(&[v])));
    let names = pool.add(&words(&[1, 0xa9]));
    let chunks: [(&[u8; 4], Vec<u8>); 18] = [
        (b"GKVT", words(&[1, 2, 1, 0xa1, 0xa2, 0])),
        (b"GKVL", words(&[2, 1, 7, 8, list, properties])),
        (b"SCLU", words(&[1, 0x10, 0x20, 0, 0])),
        (b"SCDE", words(&[1, 1, 0x0800_1004])),
        (b"SCDO", words(&[1, link])),
        // One entry for a volume, and one for anything.
        (b"CSLU", words(&[1, 0x10, 2, 0, 0, 8, 24])),
        (b"CAKT", words(&[1, 0xa4, 0])),
        (b"CDLU", words(&[1, 1, 3, 0, 0, 0, 0, 1, 12, 8, 0])),
        (
            b"CDDE",
            words(&[1, 0x4001, 0x99, 2, 0x4001, 0x99, 0x4001, 0x98]),
        ),
        (b"CDDO", words(&[1, loud, 2, quiet, usual])),
        (b"MTKT", words(&[1, 0x10, 0xc4, 0])),
        (b"MTKL", words(&[1, 0xc4, names])),
        (b"MTLU", words(&[1, 1, 2, 0, 0])),
        (b"MTDE", words(&[1, 0x4001, 0x0800_1019])),
        (b"MTDO", words(&[1, loud])),
        (b"PPTC", words(&[1, 0x98])),
        (
            b"MODM",
            [
                words(&[1, 40, 2, 1, 1, 24, 0x3_0002, 2, 0x1700, 0x1_0003]),
                words(&[0]),
                b"a.sb".to_vec(),
            ]
            .concat(),
        ),
        (b"POOL", pool.0),
    ];
    let body: Vec<u8> = chunks
        .iter()
        .flat_map(|(name, data)| {
            let len = (data.len() as u32).to_le_bytes();
            [&name[..], &len, data].concat()
        })
        .collect();
    [b"ACDB".to_vec(), words(&[0, body.len() as u32]), body].concat()
}
const PLAY: [Key; 2] = [Key { id: 0xa2, value: 8 }, Key { id: 0xa1, value: 7 }];

#[test]
fn a_use_case_with_its_settings() {
    let file = file();
    let all = Database::new(&file).unwrap();
    let graph = all.graph(&PLAY).unwrap();
    let parts: Vec<_> = graph.sub_graphs().map(Result::unwrap).collect();
    assert_eq!([parts[0].id, parts[1].id], [0x10, 0x20]);
    assert_eq!(parts[0].to.iter().collect::<Vec<_>>(), [0x20]);
    assert_eq!(parts[1].to.iter().len(), 0);
    let property = graph.properties(0x20).unwrap().next().unwrap().unwrap();
    assert_eq!((property.instance, property.id), (1, 0x0800_1002));
    assert_eq!(property.data, words(&[0x4002]));
    let link = all.connection(0x10, 0x20).unwrap().next().unwrap().unwrap();
    assert_eq!(link.data, words(&[1, 0x4001, 1, 0x4002, 2]));
    assert_eq!(all.connection(0x20, 0x10).err(), Some(Error::Missing));
    for (keys, expected) in [
        (&[key(0xa4, 3)][..], vec![(0x99, 9), (0x98, 5)]),
        (&[], vec![(0x99, 1), (0x98, 5)]),
    ] {
        let mut got = vec![];
        all.calibration(0x10, keys, |p: Param| {
            got.push((p.id, u32::from(p.data[0])));
            Ok(())
        })
        .unwrap();
        assert_eq!(got, expected);
    }
    assert_eq!(all.is_persistent(0x98), Ok(true));
    assert_eq!(all.is_persistent(0x99), Ok(false));
    let port = all.tag(0x10, 0xc4, &[key(0xa9, 2)]).unwrap();
    let port: Vec<_> = port.map(|p| p.unwrap().data[0]).collect();
    assert_eq!(port, [9]);
    assert_eq!(
        all.tag(0x10, 0xc4, &[key(0xa9, 3)]).err(),
        Some(Error::Missing)
    );
    let library = all.registrations(2).unwrap().next().unwrap().unwrap();
    assert_eq!((library.module, library.kind), (0x1700, 2));
    assert_eq!((library.file, library.tag), (&b"a.s"[..], &b"b"[..]));
}
#[test]
fn unknown_keys_and_other_files() {
    let file = file();
    let all = Database::new(&file).unwrap();
    assert_eq!(all.graph(&PLAY[..1]).err(), Some(Error::Missing));
    let other = [PLAY[0], key(0xa1, 6)];
    assert_eq!(all.graph(&other).err(), Some(Error::Missing));
    assert_eq!(Database::new(b"RIFF00000000").err(), Some(Error::Magic));
    assert_eq!(Database::new(&file[..40]).err(), Some(Error::Malformed));
}
proptest! {
    /// Damage gives an error or other values, never a panic or an endless list.
    #[test]
    fn damage_is_harmless(changes in prop::collection::vec((12usize..900, any::<u8>()), 1..6)) {
        let mut file = file();
        for (at, to) in changes {
            if let Some(b) = file.get_mut(at) {
                *b = to;
            }
        }
        let all = Database::new(&file).unwrap();
        if let Ok(graph) = all.graph(&PLAY) {
            for one in graph.sub_graphs().take(100).flatten() {
                if let Ok(p) = graph.properties(one.id) {
                    assert!(p.count() < file.len());
                }
            }
        }
        let _ = all.connection(0x10, 0x20).map(Iterator::count);
        let _ = all.calibration(0x10, &[key(0xa4, 3)], |_| Ok(()));
        let _ = all.tag(0x10, 0xc4, &[key(0xa9, 2)]).map(Iterator::count);
        let _ = all.registrations(2).map(Iterator::count);
        let _ = all.is_persistent(1);
    }
}

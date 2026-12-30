//! `ACDB=<path> KEYS=a1000000=a100000e,.. cargo test -p halos-acdb vendor_file -- --nocapture` prints a use case.
use acdb::{Database, Key};
fn hex(s: &str) -> u32 {
    u32::from_str_radix(s.trim_start_matches("0x"), 16).unwrap()
}
fn keys(name: &str) -> Vec<Key> {
    let all = std::env::var(name).unwrap_or_default();
    let all = all.split(',').filter(|s| !s.is_empty());
    all.map(|s| s.split_once('=').unwrap())
        .map(|(id, value)| Key {
            id: hex(id),
            value: hex(value),
        })
        .collect()
}
#[test]
fn vendor_file() {
    let Ok(path) = std::env::var("ACDB") else {
        return;
    };
    let file = std::fs::read(path).unwrap();
    let all = Database::new(&file).unwrap();
    println!("early {:x?}", all.early(2).map(Iterator::collect::<Vec<_>>));
    for m in all.registrations(2).unwrap() {
        let m = m.unwrap();
        println!(
            "library {:x} type {} {} {}",
            m.module,
            m.kind,
            m.file.escape_ascii(),
            m.tag.escape_ascii()
        );
    }
    let graph = all.graph(&keys("KEYS")).unwrap();
    for g in graph.sub_graphs() {
        let g = g.unwrap();
        println!(
            "sub-graph {:x} to {:x?}",
            g.id,
            g.to.iter().collect::<Vec<_>>()
        );
        for p in graph.properties(g.id).unwrap() {
            let p = p.unwrap();
            println!(
                "  property {:x} {:x} {:x?}",
                p.instance,
                p.id,
                p.data
                    .chunks(4)
                    .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
                    .collect::<Vec<_>>()
            );
        }
        for to in g.to.iter() {
            for p in all.connection(g.id, to).unwrap() {
                let p = p.unwrap();
                println!(
                    "  link to {to:x}: {:x} {:x?}",
                    p.id,
                    p.data
                        .chunks(4)
                        .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
                        .collect::<Vec<_>>()
                );
            }
        }
        all.choices(g.id, |ids, values| {
            println!(
                "  choice {:x?} {:x?}",
                ids.iter().collect::<Vec<_>>(),
                values.iter().collect::<Vec<_>>()
            );
        })
        .unwrap();
        all.calibration(g.id, &keys("CAL"), |p| {
            println!(
                "  setting {:x} {:x} persistent {} {} bytes {:02x?}",
                p.instance,
                p.id,
                all.is_persistent(p.id).unwrap(),
                p.data.len(),
                p.data.iter().take(96).collect::<Vec<_>>()
            );
            Ok(())
        })
        .unwrap();
    }
}

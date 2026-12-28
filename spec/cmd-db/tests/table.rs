//! Lookups in tables laid out as the firmware does.
use cmd_db::{Accelerator, Db, ENTRY, HEADER, MAGIC, Name, accelerator, aux, same_resource};
use proptest::prelude::*;

type Row<'a> = (&'a str, u32, &'a [u8]);
fn table(slaves: &[(u16, &[Row])], standalone: bool) -> Vec<u8> {
    let mut head = vec![0; HEADER];
    head[4..8].copy_from_slice(&MAGIC);
    head[HEADER - 4] = u8::from(standalone);
    let mut body = Vec::new();
    for (i, (id, rows)) in slaves.iter().enumerate() {
        let at = body.len();
        let data = at + rows.len() * ENTRY;
        let mut blob = Vec::<u8>::new();
        for (name, addr, aux) in *rows {
            body.extend(Name::new(name).unwrap().0);
            body.extend([0; 8]);
            body.extend(addr.to_le_bytes());
            body.extend((aux.len() as u16).to_le_bytes());
            body.extend((blob.len() as u16).to_le_bytes());
            blob.extend(*aux);
        }
        body.extend(blob);
        let o = 8 + i * 16;
        for (j, v) in [*id, at as u16, data as u16, rows.len() as u16, 0x0102]
            .into_iter()
            .enumerate()
        {
            head[o + j * 2..o + j * 2 + 2].copy_from_slice(&v.to_le_bytes());
        }
    }
    head.extend(body);
    head
}

#[test]
fn finds_every_accelerator() {
    let cx: Vec<u8> = [0u16, 16, 48, 64, 0]
        .into_iter()
        .flat_map(u16::to_le_bytes)
        .collect();
    let t = table(
        &[
            (3, &[("cx.lvl", 0x3_0000, &cx), ("xo.lvl", 0x3_0080, &[])]),
            (4, &[("ldob1", 0x4_1100, &[])]),
            (5, &[("SH0", 0x5_0000, &[0, 0, 0, 0, 32, 0, 2, 0])]),
        ],
        false,
    );
    let db = Db::new(t.as_slice()).unwrap();
    assert!(!db.standalone());
    assert_eq!(db.slaves().count(), 3);
    assert_eq!(db.slave(1).unwrap().version, 0x0102);
    let cx = db.get("cx.lvl").unwrap();
    assert_eq!(accelerator(cx.addr), Some(Accelerator::Arc));
    let l = aux::Levels::read(&db, &cx).unwrap();
    assert_eq!(l.corners(), [0, 16, 48, 64]);
    assert_eq!(
        (l.at_least(17), l.at_least(65), l.top()),
        (Some(2), None, 3)
    );
    assert_eq!(aux::Levels::read(&db, &db.get("xo.lvl").unwrap()), None);
    let sh = db.get("SH0").unwrap();
    assert_eq!(
        aux::Bcm::read(&db, &sh),
        Some(aux::Bcm {
            unit: 1,
            width: 32,
            vcd: 2
        })
    );
    assert_eq!(db.get("SH1"), None);
    assert_eq!(db.get("resource9"), None);
    assert_eq!(db.get("ldob1").unwrap().addr, 0x4_1100);
    assert!(same_resource(0x4_1100, 0x4_1108));
    assert!(!same_resource(0x3_0080, 0x3_0084));
}

#[test]
fn rejects_foreign_memory() {
    let mut t = table(&[], true);
    assert!(Db::new(t.as_slice()).unwrap().standalone());
    assert!(Db::new(&t[..HEADER - 1]).is_none());
    t[5] ^= 1;
    assert!(Db::new(t.as_slice()).is_none());
}

proptest! {
    /// Agrees with a scan of the source rows, whatever is behind the table.
    #[test]
    fn lookup_matches_rows(addrs in prop::collection::vec(0u32..0x8_0000, 0..20), cut in 0usize..64) {
        let names: Vec<String> = (0..addrs.len()).map(|i| format!("r{}", i % 13)).collect();
        let rows: Vec<Row> = names.iter().zip(&addrs).map(|(n, a)| (n.as_str(), *a, &b"ab"[..])).collect();
        let t = table(&[(4, &rows)], false);
        let db = Db::new(t.as_slice()).unwrap();
        for n in &names {
            let want = rows.iter().find(|r| r.0 == n && r.1 != 0).map(|r| r.1);
            prop_assert_eq!(db.get(n).map(|e| e.addr), want);
        }
        let short = &t[..t.len() - cut.min(t.len() - HEADER)];
        let db = Db::new(short).unwrap();
        for n in &names {
            if let Some(e) = db.get(n) {
                let mut b = [0; 2];
                prop_assert_eq!(db.read(&e, &mut b), 2);
                prop_assert_eq!(&b, b"ab");
            }
        }
    }
    #[test]
    fn garbage_never_panics(mut b in prop::collection::vec(any::<u8>(), HEADER..600)) {
        b[4..8].copy_from_slice(&MAGIC);
        let db = Db::new(b.as_slice()).unwrap();
        let mut out = [0; 64];
        for s in db.slaves() {
            for i in 0..s.count {
                if let Some(e) = db.entry(s, i) {
                    db.read(&e, &mut out);
                    let _ = aux::Levels::read(&db, &e);
                }
            }
        }
    }
}

//! The chip's tables against the vendor's.
//!
//! `GPU_REF_DIR` is the `reference` directory. Without it these tests say so
//! and pass.
#![allow(clippy::std_instead_of_core)]
use adreno_gen8::Chip;
use std::collections::BTreeMap;
use std::{fs, path::PathBuf};

struct Vendor {
    /// Numbers by name.
    regs: BTreeMap<String, u32>,
    tables: String,
}

fn vendor() -> Option<Vendor> {
    let Some(root) = std::env::var_os("GPU_REF_DIR").map(PathBuf::from) else {
        eprintln!("skipped: GPU_REF_DIR is not set");
        return None;
    };
    let dir = "android_kernel_oneplus_sm8850-modules/qcom/opensource/graphics-kernel";
    let read = |f: &str| fs::read_to_string(root.join(dir).join(f)).expect(f);
    let header = read("gen8_reg.h");
    let regs = header.lines().filter_map(|l| {
        let mut words = l.strip_prefix("#define")?.split_whitespace();
        let (name, value) = (words.next()?, words.next()?);
        let value = value.trim_matches(|c| c == '(' || c == ')');
        Some((name.to_owned(), number(value)?))
    });
    Some(Vendor {
        regs: regs.collect(),
        tables: read("adreno-gpulist.h") + &read("adreno_gen8.c"),
    })
}
fn number(s: &str) -> Option<u32> {
    s.strip_prefix("0x")
        .map_or_else(|| s.parse().ok(), |h| u32::from_str_radix(h, 16).ok())
}
fn chip() -> &'static Chip {
    Chip::find(0x4405_0a01).unwrap()
}

impl Vendor {
    /// The body of a C table, without comments.
    fn body(&self, head: &str) -> String {
        let at = self
            .tables
            .split_once(&format!("{head}[] = {{"))
            .expect(head)
            .1;
        let mut left = at.split_once("\n};").unwrap().0;
        let mut out = String::new();
        while let Some((before, rest)) = left.split_once("/*") {
            out.push_str(before);
            left = rest.split_once("*/").unwrap().1;
        }
        out + left
    }
    fn rows(&self, head: &str) -> Vec<Vec<String>> {
        let body = self.body(head);
        let rows = body
            .split('{')
            .skip(1)
            .map(|r| r.split_once('}').unwrap().0);
        rows.map(|r| r.split(',').map(|w| w.trim().to_owned()).collect())
            .collect()
    }
    /// `NAME`, `NAME + 3`, a number, `BIT(n)` or several of them.
    fn value(&self, s: &str) -> u32 {
        let term = |t: &str| {
            let t = t.trim().trim_matches(|c| c == '(' || c == ')');
            if let Some(n) = t.strip_prefix("BIT(") {
                return 1 << pipe(n).or_else(|| number(n)).unwrap();
            }
            number(t).unwrap_or_else(|| *self.regs.get(t).unwrap_or_else(|| panic!("{t}")))
        };
        if let Some((a, b)) = s.split_once('+') {
            return term(a) + term(b);
        }
        s.split('|').map(term).fold(0, |a, b| a | b)
    }
    fn list(&self, head: &str) -> Vec<u32> {
        let body = self.body(head);
        let names = body.split(',').map(str::trim).filter(|w| !w.is_empty());
        names.map(|w| self.value(w)).collect()
    }
}
fn pipe(name: &str) -> Option<u32> {
    let names = [
        "NONE", "BR", "BV", "LPAC", "AQE0", "AQE1", "DDE_BR", "DDE_BV",
    ];
    let name = name.strip_prefix("PIPE_")?;
    names.iter().position(|n| *n == name).map(|i| i as u32)
}

#[test]
fn static_registers() {
    let Some(v) = vendor() else { return };
    let theirs: Vec<_> = v
        .rows("gen8_2_0_nonctxt_regs")
        .iter()
        .filter(|r| r.len() > 1)
        .map(|r| (v.value(&r[0]), v.value(&r[1]), v.value(&r[2])))
        .collect();
    let ours: Vec<_> = chip()
        .statics
        .iter()
        .map(|w| ((w.offset / 4) as u32, w.value, u32::from(w.pipes)))
        .collect();
    assert_eq!(ours, theirs);
}

#[test]
fn protection() {
    let Some(v) = vendor() else { return };
    let base = v.regs["GEN8_CP_PROTECT_REG_GLOBAL"];
    let theirs: Vec<_> = v
        .rows("gen8_2_0_protected_regs")
        .iter()
        .filter(|r| r[0] != "0")
        .map(|r| {
            let n = |i: usize| v.value(&r[i]);
            (n(0) - base, n(1), n(2), n(3))
        })
        .collect();
    let ours: Vec<_> = chip()
        .protect
        .iter()
        .map(|s| (u32::from(s.slot), s.first, s.last, u32::from(s.secret)))
        .collect();
    assert_eq!(ours, theirs);
}

#[test]
fn filter_weights_and_bus() {
    let Some(v) = vendor() else { return };
    let values = |head| -> Vec<u32> { v.rows(head).iter().map(|r| v.value(&r[1])).collect() };
    let theirs = values("gen8_0_0_bicubic_regs");
    assert_eq!(theirs[theirs.len() - 19..], chip().bicubic[..]);
    let theirs: Vec<_> = v
        .rows("gen8_0_0_gbif_cx_regs")
        .iter()
        .map(|r| (v.value(&r[0]), v.value(&r[1])))
        .collect();
    for w in chip().gbif {
        assert!(theirs.contains(&((w.offset / 4) as u32, w.value)), "{w:?}");
    }
    let qos = (v.regs["GEN8_GMUCX_MRC_GBIF_QOS_CTRL"], chip().mrc_qos);
    assert!(theirs.contains(&qos));
    assert_eq!(theirs.len(), chip().gbif.len() + 1);
}

/// What is restored: the same registers, whatever their order.
#[test]
fn restore_lists() {
    let Some(v) = vendor() else { return };
    let sorted = |mut l: Vec<u32>| {
        l.sort_unstable();
        l
    };
    let theirs = |head| sorted(v.list(head));
    let ours = sorted(chip().ifpc_list().collect());
    assert_eq!(ours, theirs("gen8_2_0_ifpc_pwrup_reglist"));
    let ours = sorted(chip().restore_list().collect());
    assert_eq!(ours, theirs("gen8_2_0_pwrup_reglist"));
    let theirs: Vec<_> = v
        .rows("gen8_2_0_pwrup_extlist")
        .iter()
        .map(|r| (v.value(&r[0]), v.value(&r[1])))
        .collect();
    let banked = chip().restore_banked.iter();
    let ours: Vec<_> = banked.map(|(r, p)| (*r, u32::from(*p))).collect();
    assert_eq!(ours, theirs);
}

/// Every register this crate names, by the vendor's number.
#[test]
fn register_numbers() {
    use adreno_gen8::regs::{CORE, GMU, GMU_BASE, MISC, MISC_BASE};
    let Some(v) = vendor() else { return };
    let mut missing = Vec::new();
    for (map, base) in [(CORE, 0), (GMU, GMU_BASE), (MISC, MISC_BASE)] {
        for r in map {
            let number = ((r.offset + base) / 4) as u32;
            match v.regs.get(&format!("GEN8_{}", r.name)) {
                Some(theirs) => assert_eq!(number, *theirs, "{}", r.name),
                None => missing.push(r.name),
            }
        }
    }
    eprintln!("not in gen8_reg.h under that name: {missing:?}");
    assert!(missing.len() < 12, "{missing:?}");
}

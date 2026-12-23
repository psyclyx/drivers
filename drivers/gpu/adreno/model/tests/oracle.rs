//! The register map against the files Linux ships. Set `GPU_REF_DIR` to the
//! `reference` directory; without it the test says so and passes.
#![allow(clippy::std_instead_of_core)]
use adreno::regs::{CORE, CX_MISC, GPUCC, GPUCC_BASE, WRAPPER, WRAPPER_BASE};
use hw::regmap::{RegInfo, Shape};
use std::{collections::BTreeMap, fs, path::PathBuf};

fn attr<'a>(line: &'a str, name: &str) -> Option<&'a str> {
    let rest = line.split_once(&format!(" {name}=\""))?.1;
    Some(rest.split_once('"')?.0)
}
fn number(text: &str) -> usize {
    let t = text.to_lowercase();
    t.strip_prefix("0x").map_or_else(
        || t.parse().unwrap(),
        |hex| usize::from_str_radix(hex, 16).unwrap(),
    )
}

/// Upstream registers (name to number) and bit fields (owner to fields).
#[derive(Default)]
struct Upstream {
    regs: BTreeMap<String, usize>,
    fields: BTreeMap<String, BTreeMap<String, (u32, u32)>>,
}
impl Upstream {
    fn load(&mut self, text: &str) {
        let mut owner = String::new();
        for line in text.lines() {
            let Some(name) = attr(line, "name") else {
                continue;
            };
            let a6xx = attr(line, "variants").is_none_or(|v| v.starts_with("A6XX"));
            let tag = line.trim_start();
            if tag.starts_with("<bitfield") {
                let ends = attr(line, "low").zip(attr(line, "high"));
                let Some((lo, hi)) = ends.or(attr(line, "pos").map(|p| (p, p))) else {
                    continue;
                };
                let (lo, hi) = (number(lo) as u32, number(hi) as u32);
                self.fields
                    .entry(owner.clone())
                    .or_default()
                    .insert(name.into(), (lo, hi + 1 - lo));
            } else if tag.starts_with("<bitset") {
                owner = name.into();
            } else if tag.starts_with("<reg") || tag.starts_with("<array") {
                if name == "REG" {
                    // An array element: its type describes the array.
                    if let Some(of) = attr(line, "type") {
                        let shared = self.fields.get(of).cloned().unwrap_or_default();
                        self.fields.entry(owner.clone()).or_default().extend(shared);
                    }
                    continue;
                }
                owner = if a6xx { name.into() } else { "other".into() };
                if !a6xx {
                    continue;
                }
                let at = number(attr(line, "offset").unwrap());
                self.regs.insert(name.into(), at);
                if tag.starts_with("<reg64") {
                    for (suffix, add) in [("_LO", 0), ("_HI", 1)] {
                        self.regs.insert(format!("{name}{suffix}"), at + add);
                    }
                }
                if let Some(of) = attr(line, "type") {
                    let shared = self.fields.get(of).cloned().unwrap_or_default();
                    self.fields.entry(name.into()).or_default().extend(shared);
                }
            }
        }
    }
}

#[test]
fn registers_match_linux() {
    let Some(root) = std::env::var_os("GPU_REF_DIR").map(PathBuf::from) else {
        eprintln!("skipped: GPU_REF_DIR is not set");
        return;
    };
    let xml = root.join("linux/drivers/gpu/drm/msm/registers/adreno");
    let read = |p: PathBuf| fs::read_to_string(&p).unwrap_or_else(|e| panic!("{p:?}: {e}"));
    let mut up = Upstream::default();
    // Bit sets that registers refer to come first. The common file names the
    // ring control fields; its older offsets are replaced by a6xx.xml.
    for file in [
        "adreno_common.xml",
        "a6xx_enums.xml",
        "a6xx.xml",
        "a6xx_gmu.xml",
    ] {
        up.load(&read(xml.join(file)));
    }
    let header = read(root.join("android_kernel_oneplus_sm4350/drivers/gpu/msm/a6xx_reg.h"));
    let mut vendor: BTreeMap<String, usize> = BTreeMap::new();
    for line in header.lines().filter(|l| l.starts_with("#define A6XX_")) {
        let mut word = line.split_whitespace().skip(1);
        if let (Some(n), Some(v)) = (word.next(), word.next())
            && v.to_lowercase().starts_with("0x")
        {
            let n = n.trim_start_matches("A6XX_");
            let n = n.trim_start_matches("GPU_CX_MISC_");
            vendor.insert(n.into(), number(v));
        }
    }

    let rows = CORE
        .iter()
        .map(|r| (r, r.offset))
        .chain(WRAPPER.iter().map(|r| (r, r.offset + WRAPPER_BASE)))
        .chain(GPUCC.iter().map(|r| (r, r.offset + GPUCC_BASE)))
        .chain(CX_MISC.iter().map(|r| (r, r.offset)));
    let (mut total, mut in_up, mut in_vendor, mut bits) = (0, 0, 0, 0);
    let mut alone: Vec<&str> = Vec::new();
    let mut wrong: Vec<String> = Vec::new();
    let mut unnamed: Vec<String> = Vec::new();
    for (reg, byte) in rows {
        total += 1;
        let RegInfo { name, shape, .. } = *reg;
        let at = byte / 4;
        // Upstream writes arrays without an element name.
        let plain = name.trim_end_matches("_REG").trim_end_matches("_0");
        let first = name.trim_end_matches("_0_LO");
        let a = [name, plain, first, name.trim_end_matches("_LO")]
            .iter()
            .find_map(|n| up.regs.get(*n));
        let b = vendor.get(name);
        for (source, value, count) in [("upstream", a, &mut in_up), ("vendor", b, &mut in_vendor)] {
            match value {
                Some(v) if *v == at => *count += 1,
                Some(v) => wrong.push(format!("{name}: {at:#x}, {source} has {v:#x}")),
                None => {}
            }
        }
        if a.is_none() && b.is_none() {
            alone.push(name);
        }
        if let Shape::Array { count, stride } = shape {
            // The vendor numbers the elements where it names them.
            let stem = name.trim_end_matches("_0");
            if let Some(v) = vendor.get(&format!("{stem}_{}", count - 1)) {
                assert_eq!(*v, at + (count - 1) * stride / 4, "{name}");
            }
        }
        let known = up.fields.get(name).or_else(|| up.fields.get(plain));
        for f in reg.fields {
            match known.and_then(|k| k.get(f.name)) {
                Some(&(lo, width)) if (lo, width) == (f.shift, f.width) => bits += 1,
                Some(got) => wrong.push(format!("{name}.{}: upstream {got:?}", f.name)),
                None => unnamed.push(format!("{name}.{}", f.name)),
            }
        }
    }
    println!("{total} registers: {in_up} match upstream, {in_vendor} match the vendor");
    println!("{bits} fields match upstream; named here only: {unnamed:?}");
    println!("in neither source: {alone:?}");
    assert!(wrong.is_empty(), "{wrong:#?}");
    assert!(alone.is_empty(), "{alone:?}");
}

//! The chip's tables against both Linux drivers, and the real microcode.
//!
//! `GPU_REF_DIR` is the `reference` directory, `GPU_FW_DIR` the directory
//! of firmware images. A test whose variable is not set says so and passes.
#![allow(clippy::std_instead_of_core)]
use adreno::chip::Write;
use adreno::{Chip, ChipId, Config, Globals, Microcode, Pages, Queue, Variant};
use hw::dma::HostDma;
use hw::{BusAddr, regmap};
use std::{fs, path::PathBuf};

fn dir(name: &str) -> Option<PathBuf> {
    let dir = std::env::var_os(name).map(PathBuf::from);
    if dir.is_none() {
        eprintln!("skipped: {name} is not set");
    }
    dir
}
fn chip() -> &'static Chip {
    Chip::find(ChipId(0x0601_0900), Variant::Wrapper).unwrap()
}

/// The rows of the C table that starts at `head`, as the text between each
/// row's delimiters.
fn rows<'a>(text: &'a str, head: &str, open: char, close: char) -> Vec<Vec<&'a str>> {
    let body = text.split_once(head).expect(head).1;
    let body = body.split_once("= {").unwrap().1;
    let body = body.split_once("\n};").unwrap().0;
    body.lines()
        .filter_map(|l| Some(l.split_once(open)?.1.split_once(close)?.0))
        .map(|r| r.split(',').map(str::trim).collect())
        .filter(|r: &Vec<_>| r.len() > 1)
        .collect()
}
fn hex(s: &str) -> u32 {
    u32::from_str_radix(&s.to_lowercase().replace("0x", ""), 16).unwrap()
}
fn name(w: &Write) -> &'static str {
    regmap::lookup(adreno::regs::CORE, w.offset)
        .unwrap()
        .reg
        .name
}

struct Linux {
    vendor: String,
    upstream: String,
}
fn linux() -> Option<Linux> {
    let root = dir("GPU_REF_DIR")?;
    let read = |p: &str| fs::read_to_string(root.join(p)).unwrap_or_else(|e| panic!("{p}: {e}"));
    Some(Linux {
        vendor: read("android_kernel_oneplus_sm4350/drivers/gpu/msm/adreno-gpulist.h"),
        upstream: read("linux/drivers/gpu/drm/msm/adreno/a6xx_catalog.c"),
    })
}

/// Same registers, same order, same values, except the one value on which
/// the two Linux drivers disagree.
#[test]
fn clock_gating() {
    let Some(linux) = linux() else { return };
    let ours: Vec<_> = chip().gating.iter().map(|w| (name(w), w.value)).collect();
    let theirs = |text, head, prefix| -> Vec<(String, u32)> {
        rows(text, head, '{', '}')
            .iter()
            .map(|r| (r[0].strip_prefix(prefix).unwrap().into(), hex(r[1])))
            .collect()
    };
    let vendor = theirs(&linux.vendor, "a615_hwcg_regs[]", "A6XX_");
    let upstream = theirs(&linux.upstream, "a615_hwcg[]", "REG_A6XX_");
    assert_eq!((vendor.len(), upstream.len()), (63, 63));
    let mut differ = Vec::new();
    for ((o, v), u) in ours.iter().zip(&vendor).zip(&upstream) {
        assert_eq!((o.0, o.1), (v.0.as_str(), v.1));
        assert_eq!(o.0, u.0);
        if o.1 != u.1 {
            differ.push((o.0, u.1));
        }
    }
    assert_eq!(differ, [("RBBM_CLOCK_CNTL_CCU0", 0x2020)]);
}

#[test]
fn protection() {
    let Some(linux) = linux() else { return };
    let ours = chip().protect;
    let vendor = rows(&linux.vendor, "a630_protected_regs[]", '{', '}');
    assert_eq!(vendor.len(), 32);
    for (i, (o, v)) in ours.iter().zip(&vendor).enumerate() {
        assert_eq!(v[0], format!("A6XX_CP_PROTECT_REG + {i}"));
        assert_eq!((o.first, o.last), (hex(v[1]), hex(v[2])));
        assert_eq!(o.secret, v[3] == "1");
    }
    let upstream = rows(&linux.upstream, "a630_protect_regs[]", '(', ')');
    assert_eq!(upstream.len(), 32);
    for (i, (o, u)) in ours.iter().zip(&upstream).enumerate() {
        // User space gets the counter selects, 0x8d0 to 0x8dd, upstream.
        let first = if i == 9 { 0x8de } else { o.first };
        assert_eq!((first, o.last), (hex(u[0]), hex(u[0]) + hex(u[1])), "{i}");
    }
}

#[test]
fn real_microcode() {
    let Some(dir) = dir("GPU_FW_DIR") else { return };
    let file = fs::read(dir.join("a630_sqe.fw")).unwrap();
    let code = Microcode::parse(&file).unwrap();
    assert_eq!(code.body().len(), file.len() - 4);
    assert_eq!(&code.body()[..4], &file[4..8]);
    assert!(code.version() & 0xfff >= 0x190, "{:#x}", code.version());
    let page = |pa, len| HostDma::new(vec![0xff; len], BusAddr(pa));
    let pages = Pages {
        ring: page(0, 0x8000),
        shadow: page(0x1_0000, 0x1000),
        fence: page(0x2_0000, 0x1000),
        microcode: page(0x3_0000, code.body().len().next_multiple_of(0x1000)),
    };
    let cfg = Config::for_chip(ChipId(0x0601_0900), Variant::Wrapper).unwrap();
    let queue: Queue<_, 8> = Queue::new(cfg.chip, pages, &code, Globals::VENDOR_BASE, 0).unwrap();
    let copy = queue.into_buffers().microcode;
    let (body, rest) = copy.bytes().split_at(code.body().len());
    assert_eq!(body, code.body());
    assert!(rest.iter().all(|&b| b == 0));
}

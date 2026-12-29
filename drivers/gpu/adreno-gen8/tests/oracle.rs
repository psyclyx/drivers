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

impl Vendor {
    fn hfi() -> Option<(BTreeMap<String, u32>, String)> {
        let root = PathBuf::from(std::env::var_os("GPU_REF_DIR")?);
        let dir = "android_kernel_oneplus_sm8850-modules/qcom/opensource/graphics-kernel";
        let read = |f: &str| fs::read_to_string(root.join(dir).join(f)).expect(f);
        let text = read("adreno_hfi.h") + &read("kgsl_gmu_core.h") + &read("adreno_gen8.h");
        let mut names = BTreeMap::new();
        for l in text.lines() {
            let words: Vec<_> = l.split_whitespace().collect();
            let (name, value) = match words[..] {
                ["#define", name, value, ..] => (name, value),
                [name, "=", value, ..] => (name, value.trim_end_matches(',')),
                _ => continue,
            };
            let value = value.strip_prefix("BIT(").map_or_else(
                || number(value),
                |n| number(n.trim_end_matches(')')).map(|n| 1 << (n & 31)),
            );
            if let Some(v) = value {
                names.insert(name.to_owned(), v);
            }
        }
        Some((names, text))
    }
}
/// The body of `kind name {`, one line each, without comments.
fn block<'a>(text: &'a str, head: &str) -> Vec<&'a str> {
    let body = text.split_once(&format!("{head} {{")).expect(head).1;
    let body = body.split_once("\n}").unwrap().0;
    let lines = body.lines().map(|l| l.split("/*").next().unwrap().trim());
    lines
        .filter(|l| !l.starts_with('*') && (l.ends_with(',') || l.ends_with(';')))
        .collect()
}

/// Numbers of messages, features, kinds of memory and errors.
#[test]
fn message_numbers() {
    use adreno_gen8::hfi::{self, Bad, id};
    use adreno_gen8::sched::{KIND_FENCES, KIND_IPC, KIND_MEMSTORE};
    let Some((names, text)) = Vendor::hfi() else {
        return;
    };
    for (ours, name) in [
        (id::MEMORY, "F2H_MSG_MEM_ALLOC"),
        (id::START, "H2F_MSG_START"),
        (id::CORE_START, "H2F_MSG_CORE_FW_START"),
        (id::COUNTER, "F2H_MSG_GMU_CNTR_REGISTER"),
        (id::COUNTER_FREE, "F2H_MSG_GMU_CNTR_RELEASE"),
        (id::REGISTER, "H2F_MSG_REGISTER_CONTEXT"),
        (id::UNREGISTER, "H2F_MSG_UNREGISTER_CONTEXT"),
        (id::SUBMIT, "H2F_MSG_ISSUE_CMD"),
        (id::PACKETS, "H2F_MSG_ISSUE_CMD_RAW"),
        (id::RETIRED, "F2H_MSG_TS_RETIRE"),
        (id::POINTERS, "H2F_MSG_CONTEXT_POINTERS"),
        (id::BAD, "F2H_MSG_CONTEXT_BAD"),
        (id::PROCESS_TRACE, "F2H_MSG_PROCESS_TRACE"),
        (id::PLATFORM, "F2H_MSG_PLATFORM_LA"),
        (id::SIGNAL, "H2F_MSG_HW_FENCE_INFO"),
        (id::WAIT, "H2F_MSG_ISSUE_SYNCOBJ"),
        (id::QUESTION, "F2H_MSG_SYNCOBJ_QUERY"),
    ] {
        assert_eq!(u32::from(ours), names[name], "{name}");
    }
    for (ours, name) in [
        (hfi::FEATURE_SCHEDULER, "HFI_FEATURE_HWSCHED"),
        (hfi::FEATURE_PREEMPTION, "HFI_FEATURE_PREEMPTION"),
        (hfi::FEATURE_LONG_STREAMS, "HFI_FEATURE_BAIL_OUT_TIMER"),
        (hfi::FEATURE_FENCES, "HFI_FEATURE_HW_FENCE"),
        (Bad::WAIT, "GMU_SYNCOBJ_TIMEOUT_ERROR"),
        (hfi::VALUE_BIN_TIME, "HFI_VALUE_BIN_TIME"),
        (Bad::TOO_LONG, "GMU_GPU_SW_HANG"),
        (Bad::FUSE, "GMU_GPU_SW_FUSE_VIOLATION"),
    ] {
        assert_eq!(ours, names[name], "{name}");
    }
    let kinds = block(&text, "enum hfi_mem_kind");
    let kind = |name: &str| kinds.iter().position(|k| k.starts_with(name)).unwrap() as u32;
    assert_eq!(KIND_IPC, kind("HFI_MEMKIND_MMIO_IPC_CORE"));
    assert_eq!(KIND_MEMSTORE, kind("HFI_MEMKIND_MEMSTORE"));
    assert_eq!(KIND_FENCES, kind("HFI_MEMKIND_HW_FENCE"));
}

/// Each message has the words that the vendor's structure has.
#[test]
fn message_layouts() {
    use adreno_gen8::hfi::{MemoryRequest, Message};
    let Some((_, text)) = Vendor::hfi() else {
        return;
    };
    let size = |name: &str| -> usize {
        let fields = block(&text, &format!("struct {name}"));
        let words = fields.iter().map(|f| {
            let kind = f.split_whitespace().next().unwrap();
            match kind {
                "u32" => 1,
                "u64" => 2,
                // MAX_SYNCOBJ_QUERY_DWORDS
                _ if f.contains("queries[") => 4,
                // struct hfi_mem_alloc_desc
                _ => 9,
            }
        });
        words.sum()
    };
    let request = MemoryRequest {
        header: 0,
        flags: 0,
        kind: 0,
        handle: 0,
        bytes: 0,
        align: 0,
    };
    for (m, name) in [
        (Message::register(1, 0, 0, 0), "hfi_register_ctxt_cmd"),
        (Message::pointers(1, 0, 0, 0), "hfi_context_pointers_cmd"),
        (Message::unregister(1, 0), "hfi_unregister_ctxt_cmd"),
        (Message::memory(&request, 0, 0), "hfi_mem_alloc_reply_cmd"),
        (Message::signal(1, 0, 0, 0), "hfi_hw_fence_info"),
        (Message::signalled(1, 0, 0), "hfi_syncobj_query_cmd"),
    ] {
        assert_eq!(m.body().len() + 1, size(name), "{name}");
    }
    assert_eq!(size("hfi_mem_alloc_desc"), 9);
    assert_eq!(size("hfi_submit_cmd"), 8);
    assert_eq!(size("hfi_issue_ib"), 3);
    assert_eq!(size("hfi_submit_syncobj"), 5);
    assert_eq!(size("hfi_syncobj"), 8);
}

/// Packets and marks for changing rings.
#[test]
fn numbers_of_a_change() {
    use adreno_gen8::pm4;
    let Some(root) = std::env::var_os("GPU_REF_DIR").map(PathBuf::from) else {
        eprintln!("skipped: GPU_REF_DIR is not set");
        return;
    };
    let dir = "android_kernel_oneplus_sm8850-modules/qcom/opensource/graphics-kernel";
    let read = |f: &str| fs::read_to_string(root.join(dir).join(f)).expect(f);
    let text = ["adreno_pm4types.h", "adreno.h", "adreno_gen8.h"].map(read);
    let find = |name: &str| {
        let lines = text.iter().flat_map(|t| t.lines());
        let mut words = lines.map(|l| l.split_whitespace().collect::<Vec<_>>());
        let line = words.find(|w| w.first() == Some(&"#define") && w.get(1) == Some(&name));
        number(line.expect(name)[2].trim_end_matches("UL")).unwrap()
    };
    let packet = |name, len| pm4::type7(find(name) as u8, len);
    let save = pm4::save_to(0x12_3456_7000);
    let (record, user) = (
        find("SET_PSEUDO_PRIV_NON_SECURE_SAVE_ADDR"),
        find("SET_PSEUDO_NON_PRIV_SAVE_ADDR"),
    );
    assert_eq!(save[0], packet("CP_SET_PSEUDO_REGISTER", 12));
    assert_eq!(save[1..4], [find("SET_PSEUDO_SMMU_INFO"), 0, 0]);
    assert_eq!(save[4..7], [record, 0x3456_7000, 0x12]);
    assert_eq!(save[7..10], [user, 0, 0]);
    assert_eq!(save[10..], [find("SET_PSEUDO_COUNTER"), 0, 0]);
    let amble = pm4::amble(0x12_3456_7000);
    let kind = find("CP_KMD_AMBLE_TYPE") << 20 | pm4::CLEAR as u32;
    let want = [packet("CP_SET_AMBLE", 3), 0x3456_7000, 0x12, kind];
    assert_eq!(amble, want);
    let offer = pm4::give_way();
    assert_eq!(offer, [packet("CP_CONTEXT_SWITCH_YIELD", 4), 0, 0, 1, 0]);
    let magics = ["GEN8_CP_CTXRECORD_MAGIC_REF", "GEN8_CP_SMMU_INFO_MAGIC_REF"];
    assert_eq!(magics.map(find), [0xae39_9d6e, 0x2413_50d5]);
}

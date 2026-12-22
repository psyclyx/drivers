//! `regs.rs` and `iface.rs` against the C they were typed from.
//!
//! Every `#define` that evaluates to a number, every member offset of the
//! firmware interface structures and every row of kbase's register table is
//! looked up under its Linux name. A name we do not have must be on the
//! list of names we chose to leave out. Skipped where `reference/` is
//! absent.
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

use hw::regmap::{RegMap, Width};
use mali_csf::regs::{command as c, exception as e};
use mali_csf::{iface, regs};

const PANTHOR: &str = "reference/linux/drivers/gpu/drm/panthor";
const KBASE: &str = "reference/android_kernel_google_gs-6.1_google-modules/gpu/mali_kbase";

const MAPS: [RegMap; 16] = [
    regs::GPU_CONTROL,
    regs::JOB_CONTROL,
    regs::MMU_CONTROL,
    regs::CSF_USER,
    regs::IPA_CONTROL,
    iface::GLB_CONTROL,
    iface::GROUP_CONTROL,
    iface::STREAM_CONTROL,
    iface::GLB_INPUT,
    iface::GLB_OUTPUT,
    iface::CSG_INPUT,
    iface::CSG_OUTPUT,
    iface::CS_KERNEL_INPUT,
    iface::CS_KERNEL_OUTPUT,
    iface::CS_USER_INPUT_BLOCK,
    iface::CS_USER_OUTPUT_BLOCK,
];

fn root() -> Option<PathBuf> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).ancestors().nth(4)?;
    let present = root.join(PANTHOR).is_dir() && root.join(KBASE).is_dir();
    if !present {
        eprintln!("skipped: no Linux sources under {}", root.display());
    }
    present.then(|| root.to_path_buf())
}

/// Our names and values: rows, elements of arrays, and fields by mask.
#[derive(Default)]
struct Ours {
    offsets: BTreeMap<String, (u64, Width)>,
    masks: BTreeMap<String, u64>,
    hit: BTreeSet<String>,
}

impl Ours {
    fn collect() -> Self {
        let mut o = Self::default();
        for row in MAPS.into_iter().flatten() {
            let (count, stride) = match row.shape {
                hw::regmap::Shape::Array { count, stride } => (count, stride),
                _ => (1, 0),
            };
            o.offsets
                .insert(row.name.into(), (row.offset as u64, row.width));
            if count > 1 {
                for n in 0..count {
                    o.offsets.insert(
                        format!("{}_{n}", row.name),
                        ((row.offset + n * stride) as u64, row.width),
                    );
                }
            }
            for f in row.fields {
                let mask = hw::bits::mask_u64(f.shift, f.width);
                o.masks.insert(format!("{}.{}", row.name, f.name), mask);
            }
        }
        o
    }
    fn offset(&mut self, name: &str) -> Option<u64> {
        let hit = self.offsets.get(name)?.0;
        self.hit.insert(name.into());
        Some(hit)
    }
    fn mask(&mut self, name: &str) -> Option<u64> {
        let hit = *self.masks.get(name)?;
        self.hit.insert(name.into());
        Some(hit)
    }
}

/// Integer constant expressions of C, over the macros these headers use.
struct Eval<'a> {
    tokens: Vec<String>,
    at: usize,
    known: &'a BTreeMap<String, u64>,
}

impl Eval<'_> {
    fn run(text: &str, known: &BTreeMap<String, u64>) -> Option<u64> {
        let text = text.split("/*").next()?.split("//").next()?;
        let mut tokens: Vec<String> = Vec::new();
        let mut chars = text.trim().chars().peekable();
        while let Some(c) = chars.next() {
            if c.is_whitespace() {
                continue;
            }
            let mut t = String::from(c);
            if c.is_ascii_alphanumeric() || c == '_' {
                while let Some(n) = chars.next_if(|n| n.is_ascii_alphanumeric() || *n == '_') {
                    t.push(n);
                }
            } else if (c == '<' || c == '>') && chars.next_if_eq(&c).is_some() {
                t.push(c);
            }
            tokens.push(t);
        }
        // Casts change nothing here.
        let casts = ["u32", "u64", "__u32"];
        while let Some(i) = tokens
            .windows(3)
            .position(|w| w[0] == "(" && casts.contains(&w[1].as_str()) && w[2] == ")")
        {
            tokens.drain(i..i + 3);
        }
        if tokens.is_empty() {
            return None;
        }
        let mut e = Eval {
            tokens,
            at: 0,
            known,
        };
        let v = e.or()?;
        (e.at == e.tokens.len()).then_some(v)
    }
    fn eat(&mut self, t: &str) -> bool {
        let hit = self.tokens.get(self.at).is_some_and(|x| x == t);
        self.at += usize::from(hit);
        hit
    }
    fn or(&mut self) -> Option<u64> {
        let mut v = self.shift()?;
        while self.eat("|") {
            v |= self.shift()?;
        }
        Some(v)
    }
    fn shift(&mut self) -> Option<u64> {
        let mut v = self.sum()?;
        while self.eat("<<") {
            v = v.checked_shl(u32::try_from(self.sum()?).ok()?)?;
        }
        Some(v)
    }
    fn sum(&mut self) -> Option<u64> {
        let mut v = self.atom()?;
        while self.eat("+") {
            v = v.checked_add(self.atom()?)?;
        }
        Some(v)
    }
    fn atom(&mut self) -> Option<u64> {
        if self.eat("(") {
            let v = self.or()?;
            return self.eat(")").then_some(v);
        }
        let t = self.tokens.get(self.at)?.clone();
        self.at += 1;
        if t.starts_with(|c: char| c.is_ascii_digit()) {
            let digits = t.trim_end_matches(['u', 'U', 'l', 'L']);
            return match digits.strip_prefix("0x") {
                Some(h) => u64::from_str_radix(h, 16).ok(),
                None => digits.parse().ok(),
            };
        }
        if !self.eat("(") {
            return self.known.get(&t).copied();
        }
        let a = self.or()?;
        let v = match t.as_str() {
            "BIT" => 1_u64.checked_shl(u32::try_from(a).ok()?)?,
            "GENMASK" => {
                self.eat(",").then_some(())?;
                let lo = self.or()?;
                (u64::MAX >> (63 - a)) & (u64::MAX << lo)
            }
            "GPU_U" | "GPU_UL" | "GPU_ULL" => a,
            _ => return None,
        };
        self.eat(")").then_some(v)
    }
}

fn joined(path: &Path) -> String {
    std::fs::read_to_string(path)
        .unwrap_or_else(|err| panic!("{}: {err}", path.display()))
        .replace("\\\n", " ")
}

/// Object-like macros with a value, in order.
fn defines(path: &Path, known: &mut BTreeMap<String, u64>) -> Vec<(String, u64)> {
    let mut out = Vec::new();
    for line in joined(path).lines() {
        let Some(rest) = line.trim().strip_prefix("#define") else {
            continue;
        };
        let rest = rest.trim();
        let end = rest
            .find(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
            .unwrap_or(rest.len());
        let (name, body) = rest.split_at(end);
        if body.starts_with('(') {
            continue;
        }
        if let Some(v) = Eval::run(body, known) {
            known.insert(name.into(), v);
            out.push((name.into(), v));
        }
    }
    out
}

#[derive(Default)]
struct Tally {
    matched: usize,
    wrong: Vec<String>,
    absent: Vec<String>,
}

impl Tally {
    fn check(&mut self, name: &str, theirs: u64, ours: Option<u64>) {
        match ours {
            Some(v) if v == theirs => self.matched += 1,
            Some(v) => self
                .wrong
                .push(format!("{name}: ours {v:#x}, Linux {theirs:#x}")),
            None => self.absent.push(name.into()),
        }
    }
    fn finish(self, what: &str) -> usize {
        eprintln!("{what}: {} matched", self.matched);
        assert!(self.wrong.is_empty(), "{what}: {:#?}", self.wrong);
        assert!(self.absent.is_empty(), "{what}: absent {:#?}", self.absent);
        self.matched
    }
}

/// `prefix` renamed: upstream leaves out or adds words.
fn renamed(name: &str, table: &[(&str, &str)]) -> Option<String> {
    table.iter().find(|r| r.0 == name).map(|r| r.1.to_string())
}

#[test]
fn panthor_defines() {
    let Some(root) = root() else { return };
    let mut ours = Ours::collect();
    let mut t = Tally::default();
    let mut known = BTreeMap::new();
    let consts: BTreeMap<&str, u64> = BTreeMap::from([
        ("GPU_CONTROL_BASE", 0),
        ("GPU_INT_BASE", regs::GPU_IRQ_RAWSTAT.offset as u64),
        ("JOB_INT_BASE", regs::JOB_IRQ_RAWSTAT.offset as u64),
        ("MMU_INT_BASE", regs::MMU_IRQ_RAWSTAT.offset as u64),
        ("MMU_AS_BASE", regs::AS_TRANSTAB.offset as u64),
        ("MMU_AS_SHIFT", u64::from(regs::MMU_AS_STRIDE.ilog2())),
        ("MCU_CONTROL_BASE", regs::MCU_CONTROL.offset as u64),
        ("CSF_GLB_DOORBELL_ID", regs::CSF_GLB_DOORBELL_ID as u64),
        ("GPU_PWR_KEY_UNLOCK", u64::from(regs::GPU_PWR_KEY_UNLOCK)),
        ("CACHE_CLEAN", u64::from(regs::command::CACHE_CLEAN)),
        ("CACHE_INV", u64::from(regs::command::CACHE_INV)),
        (
            "GPU_COHERENCY_ACE_LITE",
            u64::from(regs::coherency::ACE_LITE),
        ),
        ("GPU_COHERENCY_ACE", u64::from(regs::coherency::ACE)),
        ("GPU_COHERENCY_NONE", u64::from(regs::coherency::NONE)),
        (
            "AS_LOCK_REGION_MIN_SIZE",
            1 << regs::AS_LOCK_REGION_MIN_SIZE_LOG2,
        ),
        ("AS_COMMAND_NOP", u64::from(regs::as_command::NOP)),
        ("AS_COMMAND_UPDATE", u64::from(regs::as_command::UPDATE)),
        ("AS_COMMAND_LOCK", u64::from(regs::as_command::LOCK)),
        ("AS_COMMAND_UNLOCK", u64::from(regs::as_command::UNLOCK)),
        ("AS_COMMAND_FLUSH_PT", u64::from(regs::as_command::FLUSH_PT)),
        (
            "AS_COMMAND_FLUSH_MEM",
            u64::from(regs::as_command::FLUSH_MEM),
        ),
        ("AS_FAULTSTATUS_ACCESS_TYPE_ATOMIC", 0),
        (
            "AS_FAULTSTATUS_ACCESS_TYPE_EX",
            u64::from(regs::access_type::EXECUTE) << 8,
        ),
        (
            "AS_FAULTSTATUS_ACCESS_TYPE_READ",
            u64::from(regs::access_type::READ) << 8,
        ),
        (
            "AS_FAULTSTATUS_ACCESS_TYPE_WRITE",
            u64::from(regs::access_type::WRITE) << 8,
        ),
        ("AS_TRANSCFG_ADRMODE_UNMAPPED", regs::adrmode::UNMAPPED),
        ("AS_TRANSCFG_ADRMODE_IDENTITY", regs::adrmode::IDENTITY),
        ("AS_TRANSCFG_ADRMODE_AARCH64_4K", regs::adrmode::AARCH64_4K),
        (
            "AS_TRANSCFG_ADRMODE_AARCH64_64K",
            regs::adrmode::AARCH64_64K,
        ),
        (
            "AS_TRANSCFG_PTW_MEMATTR_NC",
            regs::AsTranscfg::PTW_MEMATTR_NC << 24,
        ),
        (
            "AS_TRANSCFG_PTW_MEMATTR_WB",
            regs::AsTranscfg::PTW_MEMATTR_WB << 24,
        ),
        ("AS_TRANSCFG_PTW_SH_NS", regs::AsTranscfg::PTW_SH_NS << 28),
        ("AS_TRANSCFG_PTW_SH_OS", regs::AsTranscfg::PTW_SH_OS << 28),
        ("AS_TRANSCFG_PTW_SH_IS", regs::AsTranscfg::PTW_SH_IS << 28),
        (
            "AS_MEMATTR_AARCH64_INNER_ALLOC_IMPL",
            u64::from(regs::MemAttr::ALLOC_IMPL) << 2,
        ),
        (
            "AS_MEMATTR_AARCH64_SH_MIDGARD_INNER",
            u64::from(regs::MemAttr::SH_MIDGARD_INNER) << 4,
        ),
        (
            "AS_MEMATTR_AARCH64_SH_CPU_INNER",
            u64::from(regs::MemAttr::SH_CPU_INNER) << 4,
        ),
        (
            "AS_MEMATTR_AARCH64_SH_CPU_INNER_SHADER_COH",
            u64::from(regs::MemAttr::SH_CPU_INNER_SHADER_COH) << 4,
        ),
        (
            "AS_MEMATTR_AARCH64_SHARED",
            u64::from(regs::MemAttr::SHARED) << 6,
        ),
        (
            "AS_MEMATTR_AARCH64_INNER_OUTER_NC",
            u64::from(regs::MemAttr::INNER_OUTER_NC) << 6,
        ),
        (
            "AS_MEMATTR_AARCH64_INNER_OUTER_WB",
            u64::from(regs::MemAttr::INNER_OUTER_WB) << 6,
        ),
        (
            "AS_MEMATTR_AARCH64_FAULT",
            u64::from(regs::MemAttr::FAULT) << 6,
        ),
        ("MCU_CONTROL_ENABLE", u64::from(regs::McuControl::ENABLE)),
        ("MCU_CONTROL_AUTO", u64::from(regs::McuControl::AUTO)),
        ("MCU_CONTROL_DISABLE", u64::from(regs::McuControl::DISABLE)),
        ("MCU_STATUS_DISABLED", u64::from(regs::McuStatus::DISABLED)),
        ("MCU_STATUS_ENABLED", u64::from(regs::McuStatus::ENABLED)),
        ("MCU_STATUS_HALT", u64::from(regs::McuStatus::HALT)),
        ("MCU_STATUS_FATAL", u64::from(regs::McuStatus::FATAL)),
        ("MAX_CSGS", iface::MAX_CSGS as u64),
        ("MAX_CS_PER_CSG", iface::MAX_CS_PER_CSG as u64),
        ("CS_STATE_STOP", u64::from(iface::CsReq::STATE_STOP)),
        ("CS_STATE_START", u64::from(iface::CsReq::STATE_START)),
        ("CS_STATUS_WAIT_SB_SRC_NONE", 0),
        ("CS_STATUS_WAIT_SB_SRC_WAIT", 8 << 16),
        (
            "CS_STATUS_WAIT_SYNC_COND_LE",
            u64::from(iface::CsStatusWait::CONDITION_LE) << 24,
        ),
        (
            "CS_STATUS_WAIT_SYNC_COND_GT",
            u64::from(iface::CsStatusWait::CONDITION_GT) << 24,
        ),
        (
            "CS_STATUS_BLOCKED_REASON_UNBLOCKED",
            u64::from(iface::blocked_reason::UNBLOCKED),
        ),
        (
            "CS_STATUS_BLOCKED_REASON_SB_WAIT",
            u64::from(iface::blocked_reason::SB_WAIT),
        ),
        (
            "CS_STATUS_BLOCKED_REASON_PROGRESS_WAIT",
            u64::from(iface::blocked_reason::PROGRESS_WAIT),
        ),
        (
            "CS_STATUS_BLOCKED_REASON_SYNC_WAIT",
            u64::from(iface::blocked_reason::SYNC_WAIT),
        ),
        (
            "CS_STATUS_BLOCKED_REASON_DEFERRED",
            u64::from(iface::blocked_reason::DEFERRED),
        ),
        (
            "CS_STATUS_BLOCKED_REASON_RESOURCE",
            u64::from(iface::blocked_reason::RESOURCE),
        ),
        (
            "CS_STATUS_BLOCKED_REASON_FLUSH",
            u64::from(iface::blocked_reason::FLUSH),
        ),
        (
            "CSG_STATE_TERMINATE",
            u64::from(iface::CsgReq::STATE_TERMINATE),
        ),
        ("CSG_STATE_START", u64::from(iface::CsgReq::STATE_START)),
        ("CSG_STATE_SUSPEND", u64::from(iface::CsgReq::STATE_SUSPEND)),
        ("CSG_STATE_RESUME", u64::from(iface::CsgReq::STATE_RESUME)),
    ]);
    // Upstream names a field by itself, we by register and field.
    let field_of = |name: &str| -> Option<String> {
        let special = renamed(
            name,
            &[
                (
                    "GPU_L2_CONFIG_ASN_HASH_ENABLE",
                    "GPU_L2_CONFIG.ASN_HASH_ENABLE",
                ),
                ("GROUPS_L2_COHERENT", "GPU_MEM_FEATURES.COHERENT_CORE_GROUP"),
                ("AS_STATUS_AS_ACTIVE", "AS_STATUS.AS_ACTIVE"),
                ("JOB_INT_GLOBAL_IF", "JOB_IRQ_RAWSTAT.GLOBAL_IF"),
                ("CS_STATE_MASK", "CS_REQ.STATE"),
                ("CS_IDLE_PROTM_PENDING", "CS_REQ.IDLE_PROTM_PEND"),
                ("CS_PROTM_PENDING", "CS_REQ.PROTM_PEND"),
                ("CS_STATUS_WAIT_SB_MASK", "CS_STATUS_WAIT.SB_MASK"),
                ("CS_STATUS_WAIT_SB_SRC_MASK", "CS_STATUS_WAIT.SB_SOURCE"),
                (
                    "CS_STATUS_WAIT_SYNC_COND_MASK",
                    "CS_STATUS_WAIT.SYNC_WAIT_CONDITION",
                ),
                (
                    "CS_STATUS_BLOCKED_REASON_MASK",
                    "CS_STATUS_BLOCKED_REASON.REASON",
                ),
                ("CS_STATUS_WAIT_PROGRESS", "CS_STATUS_WAIT.PROGRESS_WAIT"),
                ("CS_STATUS_WAIT_PROTM", "CS_STATUS_WAIT.PROTM_PEND"),
                ("CS_STATUS_WAIT_SYNC_64B", "CS_STATUS_WAIT.SYNC_WAIT_SIZE"),
                ("CS_STATUS_WAIT_SYNC", "CS_STATUS_WAIT.SYNC_WAIT"),
                ("CSG_STATE_MASK", "CSG_REQ.STATE"),
                ("CSG_ENDPOINT_CONFIG", "CSG_REQ.EP_CFG"),
                ("CSG_EP_REQ_EXCL_COMPUTE", "CSG_EP_REQ.EXCLUSIVE_COMPUTE"),
                ("CSG_EP_REQ_EXCL_FRAGMENT", "CSG_EP_REQ.EXCLUSIVE_FRAGMENT"),
                ("CSG_EP_REQ_PRIORITY_MASK", "CSG_EP_REQ.PRIORITY"),
                ("CSG_STATUS_STATE_IS_IDLE", "CSG_STATUS_STATE.IDLE"),
                ("GLB_CFG_POWEROFF_TIMER", "GLB_REQ.CFG_PWROFF_TIMER"),
                ("GLB_PERFCNT_EN", "GLB_REQ.PRFCNT_ENABLE"),
                ("GLB_PERFCNT_SAMPLE", "GLB_REQ.PRFCNT_SAMPLE"),
                ("GLB_COUNTER_EN", "GLB_REQ.COUNTER_ENABLE"),
                ("GLB_FWCFG_UPDATE", "GLB_REQ.FIRMWARE_CONFIG_UPDATE"),
                ("GLB_IDLE_EN", "GLB_REQ.IDLE_ENABLE"),
                ("GLB_PERFCNT_THRESHOLD", "GLB_REQ.PRFCNT_THRESHOLD"),
                ("GLB_PERFCNT_OVERFLOW", "GLB_REQ.PRFCNT_OVERFLOW"),
                ("GLB_IDLE", "GLB_REQ.IDLE_EVENT"),
                ("GLB_DBG_CSF", "GLB_REQ.DEBUG_CSF_REQ"),
                ("GLB_DBG_HOST", "GLB_REQ.DEBUG_HOST_REQ"),
                (
                    "GLB_TIMER_SOURCE_GPU_COUNTER",
                    "GLB_IDLE_TIMER.TIMER_SOURCE",
                ),
            ],
        );
        special.or_else(|| {
            [
                ("GPU_IRQ_", "GPU_IRQ_RAWSTAT"),
                ("GPU_STATUS_", "GPU_STATUS"),
                ("GPU_FEATURES_", "GPU_FEATURES"),
                ("AS_FAULTSTATUS_", "AS_FAULTSTATUS"),
                ("AS_TRANSCFG_", "AS_TRANSCFG"),
                ("CS_FEATURES_", "STREAM_FEATURES"),
                ("CSG_", "CSG_REQ"),
                ("CS_", "CS_REQ"),
                ("GLB_", "GLB_REQ"),
            ]
            .iter()
            .find_map(|(prefix, reg)| {
                let f = name.strip_prefix(prefix)?;
                Some(format!("{reg}.{}", f.trim_end_matches("_MASK")))
            })
        })
    };
    // Sets of bits already checked one by one, and the state field that
    // replaces HALT and SLEEP from interface 4.1.
    let left_out = |n: &str| {
        n.ends_with("_REQ_MASK") || n.ends_with("_EVT_MASK") || n.starts_with("GLB_STATE_")
    };
    for file in [
        "panthor_gpu_regs.h",
        "panthor_mmu_regs.h",
        "panthor_fw_regs.h",
        "panthor_fw.h",
    ] {
        for (name, theirs) in defines(&root.join(PANTHOR).join(file), &mut known) {
            if left_out(&name) {
                continue;
            }
            let base = match name.as_str() {
                "MCU_CONTROL" | "MCU_STATUS" => 0x700,
                _ => 0,
            };
            let ours = consts
                .get(name.as_str())
                .copied()
                .or_else(|| field_of(&name).and_then(|f| ours.mask(&f)))
                .or_else(|| ours.offset(&name));
            t.check(&name, theirs + base, ours);
        }
    }
    assert!(t.finish("panthor defines") > 170);
}

/// The function-like macros, evaluated at 0 and 1 by substitution.
#[test]
fn panthor_indexed() {
    let Some(root) = root() else { return };
    let mut ours = Ours::collect();
    let mut t = Tally::default();
    for (file, names) in [
        (
            "panthor_gpu_regs.h",
            &["GPU_TEXTURE_FEATURES", "GPU_ASN_HASH"][..],
        ),
        ("panthor_fw_regs.h", &["CSF_DOORBELL"]),
        (
            "panthor_mmu_regs.h",
            &[
                "AS_TRANSTAB",
                "AS_MEMATTR",
                "AS_LOCKADDR",
                "AS_COMMAND",
                "AS_FAULTSTATUS",
                "AS_FAULTADDRESS",
                "AS_STATUS",
                "AS_TRANSCFG",
                "AS_FAULTEXTRA",
            ],
        ),
    ] {
        let text = joined(&root.join(PANTHOR).join(file));
        for name in names {
            let body = text
                .lines()
                .find_map(|l| l.trim().strip_prefix(&format!("#define {name}(")))
                .and_then(|l| l.split_once(')'))
                .unwrap_or_else(|| panic!("{name} not defined"));
            for n in [0_u64, 1, 2] {
                let c = body
                    .1
                    .replace("MMU_AS(as)", &format!("0x2400 + ({n} << 6)"))
                    .replace("* 0x10000", &format!("<< {}", 16))
                    .replace("* 4", "<< 2")
                    .replace(&format!("(({}) ", body.0), &format!("({n} "));
                let theirs = Eval::run(&c, &BTreeMap::new())
                    .unwrap_or_else(|| panic!("{name}: cannot read `{c}`"));
                let key = format!("{name}_{n}");
                t.check(&key, theirs, ours.offset(&key));
            }
        }
    }
    assert_eq!(t.finish("panthor indexed registers"), 36);
}

/// Member offsets of the interface structures.
#[test]
fn panthor_structures() {
    let Some(root) = root() else { return };
    let mut ours = Ours::collect();
    let mut t = Tally::default();
    let text = joined(&root.join(PANTHOR).join("panthor_fw.h"));
    let names: &[(&str, &[(&str, &str)])] = &[
        (
            "panthor_fw_ringbuf_input_iface",
            &[("insert", "CS_INSERT"), ("extract", "CS_EXTRACT_INIT")],
        ),
        (
            "panthor_fw_ringbuf_output_iface",
            &[("extract", "CS_EXTRACT"), ("active", "CS_ACTIVE")],
        ),
        (
            "panthor_fw_cs_control_iface",
            &[
                ("features", "STREAM_FEATURES"),
                ("input_va", "STREAM_INPUT_VA"),
                ("output_va", "STREAM_OUTPUT_VA"),
            ],
        ),
        (
            "panthor_fw_cs_input_iface",
            &[
                ("req", "CS_REQ"),
                ("config", "CS_CONFIG"),
                ("ack_irq_mask", "CS_ACK_IRQ_MASK"),
                ("ringbuf_base", "CS_BASE"),
                ("ringbuf_size", "CS_SIZE"),
                ("heap_start", "CS_TILER_HEAP_START"),
                ("heap_end", "CS_TILER_HEAP_END"),
                ("ringbuf_input", "CS_USER_INPUT"),
                ("ringbuf_output", "CS_USER_OUTPUT"),
                ("instr_config", "CS_INSTR_CONFIG"),
                ("instrbuf_size", "CS_INSTR_BUFFER_SIZE"),
                ("instrbuf_base", "CS_INSTR_BUFFER_BASE"),
                ("instrbuf_offset_ptr", "CS_INSTR_BUFFER_OFFSET_POINTER"),
            ],
        ),
        (
            "panthor_fw_cs_output_iface",
            &[
                ("ack", "CS_ACK"),
                ("status_cmd_ptr", "CS_STATUS_CMD_PTR"),
                ("status_wait", "CS_STATUS_WAIT"),
                ("status_req_resource", "CS_STATUS_REQ_RESOURCE"),
                ("status_wait_sync_ptr", "CS_STATUS_WAIT_SYNC_POINTER"),
                ("status_wait_sync_value", "CS_STATUS_WAIT_SYNC_VALUE"),
                ("status_scoreboards", "CS_STATUS_SCOREBOARDS"),
                ("status_blocked_reason", "CS_STATUS_BLOCKED_REASON"),
                ("status_wait_sync_value_hi", "CS_STATUS_WAIT_SYNC_VALUE_HI"),
                ("fault", "CS_FAULT"),
                ("fatal", "CS_FATAL"),
                ("fault_info", "CS_FAULT_INFO"),
                ("fatal_info", "CS_FATAL_INFO"),
                ("heap_vt_start", "CS_HEAP_VT_START"),
                ("heap_vt_end", "CS_HEAP_VT_END"),
                ("heap_frag_end", "CS_HEAP_FRAG_END"),
                ("heap_address", "CS_HEAP_ADDRESS"),
            ],
        ),
        (
            "panthor_fw_csg_control_iface",
            &[
                ("features", "GROUP_FEATURES"),
                ("input_va", "GROUP_INPUT_VA"),
                ("output_va", "GROUP_OUTPUT_VA"),
                ("suspend_size", "GROUP_SUSPEND_SIZE"),
                ("protm_suspend_size", "GROUP_PROTM_SUSPEND_SIZE"),
                ("stream_num", "GROUP_STREAM_NUM"),
                ("stream_stride", "GROUP_STREAM_STRIDE"),
            ],
        ),
        (
            "panthor_fw_csg_input_iface",
            &[
                ("req", "CSG_REQ"),
                ("ack_irq_mask", "CSG_ACK_IRQ_MASK"),
                ("doorbell_req", "CSG_DB_REQ"),
                ("cs_irq_ack", "CSG_IRQ_ACK"),
                ("allow_compute", "CSG_ALLOW_COMPUTE"),
                ("allow_fragment", "CSG_ALLOW_FRAGMENT"),
                ("allow_other", "CSG_ALLOW_OTHER"),
                ("endpoint_req", "CSG_EP_REQ"),
                ("endpoint_req2", "CSG_EP_REQ2"),
                ("suspend_buf", "CSG_SUSPEND_BUF"),
                ("protm_suspend_buf", "CSG_PROTM_SUSPEND_BUF"),
                ("config", "CSG_CONFIG"),
                ("iter_trace_config", "CSG_ITER_TRACE_CONFIG"),
            ],
        ),
        (
            "panthor_fw_csg_output_iface",
            &[
                ("ack", "CSG_ACK"),
                ("doorbell_ack", "CSG_DB_ACK"),
                ("cs_irq_req", "CSG_IRQ_REQ"),
                ("status_endpoint_current", "CSG_STATUS_EP_CURRENT"),
                ("status_endpoint_req", "CSG_STATUS_EP_REQ"),
                ("status_state", "CSG_STATUS_STATE"),
                ("resource_dep", "CSG_RESOURCE_DEP"),
            ],
        ),
        (
            "panthor_fw_global_control_iface",
            &[
                ("version", "GLB_VERSION"),
                ("features", "GLB_FEATURES"),
                ("input_va", "GLB_INPUT_VA"),
                ("output_va", "GLB_OUTPUT_VA"),
                ("group_num", "GLB_GROUP_NUM"),
                ("group_stride", "GLB_GROUP_STRIDE"),
                ("perfcnt_size", "GLB_PRFCNT_SIZE"),
                ("instr_features", "GLB_INSTR_FEATURES"),
            ],
        ),
        (
            "panthor_fw_global_input_iface",
            &[
                ("req", "GLB_REQ"),
                ("ack_irq_mask", "GLB_ACK_IRQ_MASK"),
                ("doorbell_req", "GLB_DB_REQ"),
                ("progress_timer", "GLB_PROGRESS_TIMER"),
                ("poweroff_timer", "GLB_PWROFF_TIMER"),
                ("core_en_mask", "GLB_ALLOC_EN"),
                ("perfcnt_as", "GLB_PRFCNT_JASID"),
                ("perfcnt_base", "GLB_PRFCNT_BASE"),
                ("perfcnt_extract", "GLB_PRFCNT_EXTRACT"),
                ("perfcnt_config", "GLB_PRFCNT_CONFIG"),
                ("perfcnt_csg_select", "GLB_PRFCNT_CSG_SELECT"),
                ("perfcnt_fw_enable", "GLB_PRFCNT_FW_EN"),
                ("perfcnt_csg_enable", "GLB_PRFCNT_CSG_EN"),
                ("perfcnt_csf_enable", "GLB_PRFCNT_CSF_EN"),
                ("perfcnt_shader_enable", "GLB_PRFCNT_SHADER_EN"),
                ("perfcnt_tiler_enable", "GLB_PRFCNT_TILER_EN"),
                ("perfcnt_mmu_l2_enable", "GLB_PRFCNT_MMU_L2_EN"),
                ("idle_timer", "GLB_IDLE_TIMER"),
            ],
        ),
        (
            "panthor_fw_global_output_iface",
            &[
                ("ack", "GLB_ACK"),
                ("doorbell_ack", "GLB_DB_ACK"),
                ("halt_status", "GLB_FATAL_STATUS"),
                ("perfcnt_status", "GLB_PRFCNT_STATUS"),
                ("perfcnt_insert", "GLB_PRFCNT_INSERT"),
            ],
        ),
    ];
    for (structure, members) in names {
        let body = text
            .split_once(&format!("struct {structure} {{"))
            .and_then(|(_, b)| b.split_once("\n};"))
            .unwrap_or_else(|| panic!("no struct {structure}"))
            .0;
        let mut offset = 0_u64;
        for line in body.lines() {
            let line = line.trim();
            let Some((size, decl)) = line
                .strip_prefix("u32 ")
                .map(|d| (4, d))
                .or_else(|| line.strip_prefix("u64 ").map(|d| (8, d)))
            else {
                continue;
            };
            let decl = decl.trim_end_matches(';');
            let (name, count) = match decl.split_once('[') {
                Some((n, c)) => (n, c.trim_end_matches(']').parse().unwrap()),
                None => (decl, 1),
            };
            offset = offset.next_multiple_of(size);
            if !name.starts_with("reserved") {
                let key = renamed(name, members);
                let v = key.as_ref().and_then(|k| ours.offset(k));
                t.check(&format!("{structure}.{name}"), offset, v);
                if let Some(k) = key {
                    let width = ours.offsets[&k].1.bytes() as u64;
                    assert_eq!(width, size, "width of {structure}.{name}");
                }
            }
            offset += size * count;
        }
    }
    assert!(t.finish("panthor structure members") > 90);
}

/// Exception codes, by the names of `enum drm_panthor_exception_type`.
#[test]
fn panthor_exceptions() {
    let Some(root) = root() else { return };
    let ours = BTreeMap::from([
        ("OK", e::OK),
        ("TERMINATED", e::TERMINATED),
        ("KABOOM", e::KABOOM),
        ("EUREKA", e::EUREKA),
        ("ACTIVE", e::ACTIVE),
        ("CS_RES_TERM", e::CS_RES_TERM),
        ("MAX_NON_FAULT", e::MAX_NON_FAULT),
        ("CS_CONFIG_FAULT", e::CS_CONFIG_FAULT),
        ("CS_UNRECOVERABLE", e::CS_UNRECOVERABLE),
        ("CS_ENDPOINT_FAULT", e::CS_ENDPOINT_FAULT),
        ("CS_BUS_FAULT", e::CS_BUS_FAULT),
        ("CS_INSTR_INVALID", e::CS_INSTR_INVALID),
        ("CS_CALL_STACK_OVERFLOW", e::CS_CALL_STACK_OVERFLOW),
        ("CS_INHERIT_FAULT", e::CS_INHERIT_FAULT),
        ("INSTR_INVALID_PC", e::INSTR_INVALID_PC),
        ("INSTR_INVALID_ENC", e::INSTR_INVALID_ENC),
        ("INSTR_BARRIER_FAULT", e::INSTR_BARRIER_FAULT),
        ("DATA_INVALID_FAULT", e::DATA_INVALID_FAULT),
        ("TILE_RANGE_FAULT", e::TILE_RANGE_FAULT),
        ("ADDR_RANGE_FAULT", e::ADDR_RANGE_FAULT),
        ("IMPRECISE_FAULT", e::IMPRECISE_FAULT),
        ("OOM", e::OOM),
        ("CSF_FW_INTERNAL_ERROR", e::CSF_FW_INTERNAL_ERROR),
        ("CSF_RES_EVICTION_TIMEOUT", e::CSF_RES_EVICTION_TIMEOUT),
        ("GPU_BUS_FAULT", e::GPU_BUS_FAULT),
        ("GPU_SHAREABILITY_FAULT", e::GPU_SHAREABILITY_FAULT),
        ("SYS_SHAREABILITY_FAULT", e::SYS_SHAREABILITY_FAULT),
        ("GPU_CACHEABILITY_FAULT", e::GPU_CACHEABILITY_FAULT),
        ("TRANSLATION_FAULT_0", e::TRANSLATION_FAULT_0),
        ("TRANSLATION_FAULT_1", e::TRANSLATION_FAULT_0 + 1),
        ("TRANSLATION_FAULT_2", e::TRANSLATION_FAULT_0 + 2),
        ("TRANSLATION_FAULT_3", e::TRANSLATION_FAULT_0 + 3),
        ("TRANSLATION_FAULT_4", e::TRANSLATION_FAULT_0 + 4),
        ("PERM_FAULT_0", e::PERM_FAULT_0),
        ("PERM_FAULT_1", e::PERM_FAULT_0 + 1),
        ("PERM_FAULT_2", e::PERM_FAULT_0 + 2),
        ("PERM_FAULT_3", e::PERM_FAULT_0 + 3),
        ("ACCESS_FLAG_1", e::ACCESS_FLAG_1),
        ("ACCESS_FLAG_2", e::ACCESS_FLAG_1 + 1),
        ("ACCESS_FLAG_3", e::ACCESS_FLAG_1 + 2),
        ("ADDR_SIZE_FAULT_IN", e::ADDR_SIZE_FAULT_IN),
        ("ADDR_SIZE_FAULT_OUT0", e::ADDR_SIZE_FAULT_OUT0),
        ("ADDR_SIZE_FAULT_OUT1", e::ADDR_SIZE_FAULT_OUT0 + 1),
        ("ADDR_SIZE_FAULT_OUT2", e::ADDR_SIZE_FAULT_OUT0 + 2),
        ("ADDR_SIZE_FAULT_OUT3", e::ADDR_SIZE_FAULT_OUT0 + 3),
        ("MEM_ATTR_FAULT_0", e::MEM_ATTR_FAULT_0),
        ("MEM_ATTR_FAULT_1", e::MEM_ATTR_FAULT_0 + 1),
        ("MEM_ATTR_FAULT_2", e::MEM_ATTR_FAULT_0 + 2),
        ("MEM_ATTR_FAULT_3", e::MEM_ATTR_FAULT_0 + 3),
    ]);
    let mut t = Tally::default();
    for line in joined(&root.join(PANTHOR).join("panthor_device.h")).lines() {
        let Some((name, value)) = line
            .trim()
            .strip_prefix("DRM_PANTHOR_EXCEPTION_")
            .and_then(|l| l.trim_end_matches(',').split_once(" = "))
        else {
            continue;
        };
        let theirs = Eval::run(value, &BTreeMap::new()).unwrap();
        t.check(name, theirs, ours.get(name).map(|v| u64::from(*v)));
    }
    assert_eq!(t.finish("panthor exceptions"), ours.len());
}

/// kbase's register table for architecture 11: names, offsets and widths.
#[test]
fn kbase_register_table() {
    let Some(root) = root() else { return };
    let mut ours = Ours::collect();
    let mut t = Tally::default();
    let text = joined(
        &root
            .join(KBASE)
            .join("hw_access/regmap/mali_kbase_regmap_csf.c"),
    );
    let text = text
        .split_once("kbase_regmap_v12_init")
        .unwrap()
        .0
        .replace(['\n', '\t', ' '], "");
    let mut width = BTreeMap::new();
    for s in text.split(';') {
        if let Some((name, flags)) = s
            .split_once("regmap.flags[")
            .and_then(|(_, r)| r.split_once("]="))
        {
            let w = if flags.contains("64_BIT") {
                Width::W64
            } else {
                Width::W32
            };
            width.insert(name.to_string(), w);
        }
    }
    for s in text.split(';') {
        let Some((name, offset)) = s
            .split_once("regmap.regs[")
            .and_then(|(_, r)| r.split_once("]=kbdev->reg+"))
        else {
            continue;
        };
        let theirs = Eval::run(offset, &BTreeMap::new()).unwrap();
        // The MCU's own debug block, which no source here uses.
        if name.starts_with("DEBUG_") || name.starts_with("MCU_SUBSYSTEM") {
            continue;
        }
        let (block, reg) = name.split_once("__").unwrap();
        let key = kbase_name(block, reg);
        t.check(name, theirs, ours.offset(&key));
        if let Some((_, w)) = ours.offsets.get(&key) {
            assert_eq!(*w, width[name], "width of {name}");
        }
    }
    let n = t.finish("kbase register table");
    assert!(n > 300, "{n}");
}

/// Our name of a kbase register.
fn kbase_name(block: &str, reg: &str) -> String {
    if let Some(n) = block.strip_prefix("DOORBELL_BLOCK_") {
        return format!("CSF_DOORBELL_{n}");
    }
    if block == "IPA_CONTROL" {
        return format!("IPA_CONTROL_{reg}");
    }
    if block == "USER" {
        return format!("CSF_GPU_{reg}_ID");
    }
    if block == "MMU_CONTROL" {
        return match reg.strip_prefix("AS").and_then(|r| r.split_once("__")) {
            Some((n, r)) => format!("AS_{r}_{n}"),
            None => format!("MMU_{reg}"),
        };
    }
    let special = [
        ("GPU_COMMAND", "GPU_CMD"),
        ("GPU_FAULTSTATUS", "GPU_FAULT_STATUS"),
        ("GPU_FAULTADDRESS", "GPU_FAULT_ADDR"),
        ("REVIDR", "GPU_REVID"),
        ("COHERENCY_ENABLE", "GPU_COHERENCY_PROTOCOL"),
    ];
    if let Some(n) = renamed(reg, &special) {
        return n;
    }
    for (theirs, ours) in [
        ("SYSC_ALLOC", "SYSC_ALLOC_"),
        ("SYSC_PBHA_OVERRIDE", "SYSC_PBHA_OVERRIDE_"),
    ] {
        if let Some(n) = reg.strip_prefix(theirs) {
            return format!("{ours}{n}");
        }
    }
    let bare = [
        "MCU_",
        "STACK_",
        "CSF_CONFIG",
        "SHADER_CONFIG",
        "TILER_CONFIG",
        "L2_MMU_CONFIG",
        "JOB_",
        "GPU_",
    ];
    let power = ["_READY", "_PWRON", "_PWROFF", "_PWRTRANS", "_PWRACTIVE"];
    if bare.iter().any(|p| reg.starts_with(p)) || power.iter().any(|s| reg.ends_with(s)) {
        reg.into()
    } else {
        format!("GPU_{reg}")
    }
}

/// kbase's interface offsets, masks and enumerated values.
#[test]
fn kbase_interface() {
    let Some(root) = root() else { return };
    let mut ours = Ours::collect();
    let mut known = BTreeMap::new();
    let path = root.join(KBASE).join("csf/mali_kbase_csf_registers.h");
    let all = defines(&path, &mut known);
    let comments = joined(&path);
    let mut t = Tally::default();
    let values: BTreeMap<&str, u32> = BTreeMap::from([
        ("CS_REQ_STATE_STOP", iface::CsReq::STATE_STOP),
        ("CS_REQ_STATE_START", iface::CsReq::STATE_START),
        ("CSG_REQ_STATE_TERMINATE", iface::CsgReq::STATE_TERMINATE),
        ("CSG_REQ_STATE_START", iface::CsgReq::STATE_START),
        ("CSG_REQ_STATE_SUSPEND", iface::CsgReq::STATE_SUSPEND),
        ("CSG_REQ_STATE_RESUME", iface::CsgReq::STATE_RESUME),
        (
            "CS_STATUS_WAIT_SYNC_WAIT_CONDITION_LE",
            iface::CsStatusWait::CONDITION_LE,
        ),
        (
            "CS_STATUS_WAIT_SYNC_WAIT_CONDITION_GT",
            iface::CsStatusWait::CONDITION_GT,
        ),
        (
            "CS_STATUS_WAIT_SYNC_WAIT_CONDITION_GE",
            iface::CsStatusWait::CONDITION_GE,
        ),
        ("GLB_CONTROL_BLOCK_BASE", iface::CSF_MCU_SHARED_REGION_START),
        ("GROUP_CONTROL_0", iface::CSF_GROUP_CONTROL_OFFSET as u32),
        ("STREAM_CONTROL_0", iface::CSF_STREAM_CONTROL_OFFSET as u32),
    ]);
    // Later interfaces, and engines this chip lacks.
    let newer = |n: &str| {
        [
            "NEURAL",
            "_NE_",
            "YIELD",
            "COMP_PRI",
            "64B_ALIGNED",
            "TRACE_ID",
            "TRACE_TASK",
        ]
        .iter()
        .any(|w| n.contains(w))
            || n.starts_with("GLB_REQ_STATE")
            || n.starts_with("GLB_ACK_STATE")
            || n.starts_with("GLB_ACK_IRQ_MASK_STATE")
            || n.starts_with("GLB_PRFCNT_FEATURES")
            || n == "CSG_EP_REQ_HI"
    };
    // Said elsewhere: block bases (all zero), the ACK copies of REQ values,
    // exception codes and blocked reasons (compared with upstream), and
    // details no source here uses.
    let elsewhere = |n: &str| {
        [
            "_BLOCK_BASE",
            "_BLOCK_SIZE",
            "_EXCEPTION_TYPE_",
            "_REASON_REASON_",
            "_TIMER_SOURCE_",
            "ACK_STATE_",
            "ACK_IRQ_MASK_STATE_",
            "DOORBELL",
            "PROGRESS_TIMER_STATE",
            "STATUS_REQ_RESOURCE_",
            "SCOREBOARDS_NONZERO",
            "HW_ACTIVE",
            "DVS_BUF_BUFFER_",
            "IDLE_DISABLE",
            "DEBUG_RUN_MODE_TYPE_",
        ]
        .iter()
        .any(|w| n.contains(w))
    };
    let mut absent = Vec::new();
    for (name, theirs) in &all {
        if newer(name) {
            continue;
        }
        if let Some(v) = values.get(name.as_str()) {
            t.check(name, *theirs, Some(u64::from(*v)));
            continue;
        }
        // A register offset: `FOO`, `FOO_LO` or element 0 of an array.
        let offset = ours
            .offset(name)
            .or_else(|| ours.offset(name.strip_suffix("_LO")?))
            .or_else(|| ours.offset(name.strip_suffix("_HI")?).map(|v| v + 4))
            .or_else(|| {
                let (base, n) = name.split_at(name.len() - 1);
                ours.offset(&format!("{base}_{n}"))
            });
        let described = comments.contains(&format!("#define {name} 0x"));
        if let Some(v) = offset.filter(|_| described) {
            t.check(name, *theirs, Some(v));
            continue;
        }
        // A field: `REG_FIELD_MASK`, split at some underscore.
        let Some(stem) = name.strip_suffix("_MASK") else {
            if described || name.contains("_REASON_REASON_") {
                absent.push(name.clone());
            }
            continue;
        };
        let field = stem
            .match_indices('_')
            .find_map(|(i, _)| ours.mask(&format!("{}.{}", &stem[..i], &stem[i + 1..])));
        // Whole-word fields say nothing. The shifted literals are C ints.
        match field {
            Some(v) => t.check(name, theirs & 0xffff_ffff, Some(v & 0xffff_ffff)),
            None if *theirs & 0xffff_ffff == 0xffff_ffff => {}
            None => absent.push(name.clone()),
        }
    }
    absent.retain(|n| !elsewhere(n));
    assert!(
        absent.is_empty(),
        "kbase names without a counterpart: {absent:#?}"
    );
    assert!(t.finish("kbase interface") > 200);
    let untouched: Vec<_> = ours
        .offsets
        .keys()
        .filter(|k| iface_row(k) && !ours.hit.contains(*k))
        .collect();
    eprintln!("our interface rows kbase does not name: {untouched:?}");
}

fn iface_row(name: &str) -> bool {
    ["GLB_", "GROUP_", "STREAM_", "CSG_", "CS_"]
        .iter()
        .any(|p| name.starts_with(p))
}

/// Commands, statuses and fault fields of `mali_kbase_regmap_csf_macros.h`
/// and `mali_kbase_hw_access_regmap.h`.
#[test]
fn kbase_macros() {
    let Some(root) = root() else { return };
    let mut ours = Ours::collect();
    let mut known = BTreeMap::new();
    let mut t = Tally::default();
    let mut theirs = defines(
        &root
            .join(KBASE)
            .join("hw_access/mali_kbase_hw_access_regmap.h"),
        &mut known,
    );
    theirs.extend(defines(
        &root
            .join(KBASE)
            .join("hw_access/regmap/mali_kbase_regmap_csf_macros.h"),
        &mut known,
    ));
    let theirs: BTreeMap<String, u64> = theirs.into_iter().collect();
    for (kbase, field) in [
        (
            "GPU_FAULTSTATUS_EXCEPTION_TYPE_MASK",
            "GPU_FAULT_STATUS.EXCEPTION_TYPE",
        ),
        (
            "GPU_FAULTSTATUS_ACCESS_TYPE_MASK",
            "GPU_FAULT_STATUS.ACCESS_TYPE",
        ),
        (
            "GPU_FAULTSTATUS_ADDRESS_VALID_MASK",
            "GPU_FAULT_STATUS.ADDRESS_VALID",
        ),
        (
            "GPU_FAULTSTATUS_JASID_VALID_MASK",
            "GPU_FAULT_STATUS.JASID_VALID",
        ),
        ("GPU_FAULTSTATUS_JASID_MASK", "GPU_FAULT_STATUS.JASID"),
        (
            "GPU_FAULTSTATUS_SOURCE_ID_MASK",
            "GPU_FAULT_STATUS.SOURCE_ID",
        ),
        (
            "AS_FAULTSTATUS_EXCEPTION_TYPE_MASK",
            "AS_FAULTSTATUS.EXCEPTION_TYPE",
        ),
        (
            "AS_FAULTSTATUS_ACCESS_TYPE_MASK",
            "AS_FAULTSTATUS.ACCESS_TYPE",
        ),
        ("AS_FAULTSTATUS_SOURCE_ID_MASK", "AS_FAULTSTATUS.SOURCE_ID"),
        ("AS_STATUS_AS_ACTIVE_EXT_MASK", "AS_STATUS.AS_ACTIVE"),
        ("AS_STATUS_AS_ACTIVE_INT_MASK", "AS_STATUS.AS_ACTIVE_INT"),
        ("AS_LOCKADDR_LOCKADDR_SIZE_MASK", "AS_LOCKADDR.SIZE"),
        (
            "AS_LOCKADDR_FLUSH_SKIP_LEVELS_MASK",
            "AS_LOCKADDR.FLUSH_SKIP_LEVELS",
        ),
        ("AS_LOCKADDR_LOCKADDR_BASE_MASK", "AS_LOCKADDR.BASE"),
        ("AS_TRANSCFG_MODE_MASK", "AS_TRANSCFG.ADRMODE"),
        ("AS_TRANSCFG_PTW_MEMATTR_MASK", "AS_TRANSCFG.PTW_MEMATTR"),
        ("AS_TRANSCFG_PTW_SH_MASK", "AS_TRANSCFG.PTW_SH"),
        ("AS_TRANSCFG_R_ALLOCATE_MASK", "AS_TRANSCFG.PTW_RA"),
        ("L2_FEATURES_CACHE_SIZE_MASK", "GPU_L2_FEATURES.CACHE_SIZE"),
        ("L2_CONFIG_SIZE_MASK", "GPU_L2_CONFIG.SIZE"),
        (
            "L2_CONFIG_ASN_HASH_ENABLE_MASK",
            "GPU_L2_CONFIG.ASN_HASH_ENABLE",
        ),
        (
            "L2_MMU_CONFIG_ALLOW_SNOOP_DISPARITY",
            "L2_MMU_CONFIG.ALLOW_SNOOP_DISPARITY",
        ),
        (
            "MEM_FEATURES_COHERENT_CORE_GROUP_MASK",
            "GPU_MEM_FEATURES.COHERENT_CORE_GROUP",
        ),
        (
            "GPU_STATUS_PROTECTED_MODE_ACTIVE",
            "GPU_STATUS.PROTM_ACTIVE",
        ),
        ("GPU_STATUS_GPU_DBG_ENABLED", "GPU_STATUS.DBG_ENABLED"),
        (
            "GPU_FEATURES_RAY_TRACING_MASK",
            "GPU_FEATURES.RAY_INTERSECTION",
        ),
        (
            "GPU_FEATURES_NEURAL_ENGINE_MASK",
            "GPU_FEATURES.NEURAL_ENGINE",
        ),
        (
            "MCU_CNTRL_DOORBELL_DISABLE_MASK",
            "MCU_CONTROL.DOORBELL_DISABLE",
        ),
        ("JOB_IRQ_GLOBAL_IF", "JOB_IRQ_RAWSTAT.GLOBAL_IF"),
        ("GPU_FAULT", "GPU_IRQ_RAWSTAT.FAULT"),
        ("GPU_PROTECTED_FAULT", "GPU_IRQ_RAWSTAT.PROTM_FAULT"),
        ("RESET_COMPLETED", "GPU_IRQ_RAWSTAT.RESET_COMPLETED"),
        ("POWER_CHANGED_SINGLE", "GPU_IRQ_RAWSTAT.POWER_CHANGED"),
        ("POWER_CHANGED_ALL", "GPU_IRQ_RAWSTAT.POWER_CHANGED_ALL"),
        (
            "CLEAN_CACHES_COMPLETED",
            "GPU_IRQ_RAWSTAT.CLEAN_CACHES_COMPLETED",
        ),
        ("DOORBELL_MIRROR", "GPU_IRQ_RAWSTAT.DOORBELL_MIRROR"),
        ("MCU_STATUS_GPU_IRQ", "GPU_IRQ_RAWSTAT.MCU_STATUS_CHANGED"),
    ] {
        let v = theirs
            .get(kbase)
            .unwrap_or_else(|| panic!("{kbase} not found"));
        t.check(kbase, *v, ours.mask(field));
    }
    // `GPU_COMMAND_CODE_PAYLOAD` commands, from kbase's parts.
    let part = |n: &str| theirs[&format!("GPU_COMMAND_{n}")] as u32;
    let flush = |l2: &str, lsc: &str, other: &str| {
        part("CODE_FLUSH_CACHES")
            | (part(&format!("FLUSH_CACHES_PAYLOAD_L2_{l2}"))
                | part(&format!("FLUSH_CACHES_PAYLOAD_LSC_{lsc}"))
                | part(&format!("FLUSH_CACHES_PAYLOAD_OTHER_{other}")))
                << 8
    };
    let reset = |p: &str| part("CODE_RESET") | part(&format!("RESET_PAYLOAD_{p}")) << 8;
    for (name, v, ours) in [
        ("SOFT_RESET", reset("SOFT_RESET"), c::SOFT_RESET),
        ("HARD_RESET", reset("HARD_RESET"), c::HARD_RESET),
        (
            "CYCLE_COUNT_START",
            part("CODE_TIME") | part("TIME_ENABLE") << 8,
            c::CYCLE_COUNT_START,
        ),
        (
            "CYCLE_COUNT_STOP",
            part("CODE_TIME") | part("TIME_DISABLE") << 8,
            c::CYCLE_COUNT_STOP,
        ),
        (
            "SET_PROTECTED_MODE",
            part("CODE_SET_PROTECTED_MODE"),
            c::SET_PROTECTED_MODE,
        ),
        ("CLEAR_FAULT", part("CODE_CLEAR_FAULT"), c::CLEAR_FAULT),
        (
            "CLN_L2_LSC",
            flush("CLEAN", "CLEAN", "NONE"),
            c::CACHE_CLN_L2_LSC,
        ),
        (
            "CLN_INV_L2",
            flush("CLEAN_INVALIDATE", "NONE", "NONE"),
            c::CACHE_CLN_INV_L2,
        ),
        (
            "CLN_INV_L2_LSC",
            flush("CLEAN_INVALIDATE", "CLEAN_INVALIDATE", "NONE"),
            c::CACHE_CLN_INV_L2_LSC,
        ),
        (
            "CLN_INV_LSC",
            flush("NONE", "CLEAN_INVALIDATE", "NONE"),
            c::CACHE_CLN_INV_LSC,
        ),
        (
            "CLN_INV_FULL",
            flush("CLEAN_INVALIDATE", "CLEAN_INVALIDATE", "INVALIDATE"),
            c::CACHE_CLN_INV_FULL,
        ),
    ] {
        t.check(name, u64::from(v), Some(u64::from(ours.0)));
    }
    t.finish("kbase macros");
}

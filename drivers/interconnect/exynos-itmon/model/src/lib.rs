//! ITMON register model with node gating, FIFO and optional timeout RAM.
#![forbid(unsafe_code)]
use exynos_itmon::{
    Direction, Group,
    regs::{
        DBG_CTL, ERR_LOG_CLR, ERR_LOG_EN_NODE, ERR_LOG_INFO_0, ERR_LOG_POP, ERR_LOG_STAT,
        PRTCHK_END_ADDR_LOW, PRTCHK_M_CTL, PRTCHK_S_CTL, PRTCHK_START_ADDR_LOW,
        PRTCHK_START_END_ADDR_UPPER, TMOUT_CTL, TMOUT_FRZ_STAT, TMOUT_ID, TMOUT_WR_ID,
    },
};
use hw::Reg;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};

/// Physical monitor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Mapped detector group.
    pub group: Group,
    /// Timeout transaction RAM.
    pub freeze: bool,
    /// Maximum number of retained records.
    pub depth: u8,
}
impl ModelConfig {
    /// Group with error logging and no extra capture RAM.
    #[must_use]
    pub const fn new(group: Group) -> Self {
        Self {
            group,
            freeze: false,
            depth: 64,
        }
    }
}
/// Faults independent of the normal node controls.
#[derive(Debug, Clone, Copy)]
pub enum Injection {
    /// Inherited or malformed record.
    Record([u32; 7]),
    /// Lose the next write to this register.
    Ignore(Reg<u32>),
    /// Lose registers as on a power-domain collapse.
    Reset,
}
/// Powered monitor bank.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    fifo: VecDeque<[u32; 7]>,
    frozen: BTreeMap<(usize, u32), [u32; 7]>,
    ignore: Option<usize>,
}
const LEN: usize = 0x2000;
impl Model {
    /// Empty bank with global controls disabled.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(LEN),
            regs: vec![0; LEN / 4],
            fifo: VecDeque::new(),
            frozen: BTreeMap::new(),
            ignore: None,
        }
    }
    /// Hardware configuration.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Disconnect the register window.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject a hardware condition.
    pub fn inject(&mut self, fault: Injection) {
        match fault {
            Injection::Ignore(reg) => self.ignore = Some(reg.offset),
            Injection::Record(record) => {
                if self.fifo.len() < usize::from(self.cfg.depth) {
                    self.fifo.push_back(record);
                }
            }
            Injection::Reset => {
                self.regs.fill(0);
                self.fifo.clear();
                self.frozen.clear();
                self.ignore = None;
            }
        }
    }
    /// Enqueue a transaction at a local detector. A mismatch between
    /// the request and the node controls suppresses the report.
    pub fn signal(&mut self, raw: [u32; 7]) -> bool {
        let ctrl = self.word(DBG_CTL);
        if !self.presence.is_present()
            || ctrl & 2 == 0
            || self.fifo.len() >= usize::from(self.cfg.depth)
        {
            return false;
        }
        let eid = (raw[0] >> 16) as u8;
        let Some(n) = self.cfg.group.nodes().iter().find(|n| n.eid == eid) else {
            return false;
        };
        if self.word(ERR_LOG_EN_NODE) & (1 << n.id) == 0 {
            return false;
        }
        let check = if n.eid < 128 {
            PRTCHK_M_CTL
        } else {
            PRTCHK_S_CTL
        };
        let flags = self.word(check.at(n.check.into(), 4));
        let enabled = match raw[0] & 15 {
            4 => {
                let upper = self.word(PRTCHK_START_END_ADDR_UPPER);
                let start =
                    u64::from(self.word(PRTCHK_START_ADDR_LOW)) | (u64::from(upper & 65535) << 32);
                let end =
                    u64::from(self.word(PRTCHK_END_ADDR_LOW)) | (u64::from(upper >> 16) << 32);
                let addr = u64::from(raw[2]) | (u64::from(raw[3] & 65535) << 32);
                ctrl & 8 != 0 && flags & 16 != 0 && (start..=end).contains(&addr)
            }
            6 => {
                ctrl & 4 != 0
                    && n.timeout
                        .is_some_and(|i| self.word(TMOUT_CTL.at(i.into(), 4)) & 1 != 0)
            }
            8 => ctrl & 8 != 0 && flags & 1 != 0,
            9 => ctrl & 8 != 0 && flags & 2 != 0,
            10 | 11 => ctrl & 8 != 0 && flags & 4 != 0,
            12 | 13 => ctrl & 8 != 0 && flags & 8 != 0,
            _ => true,
        };
        if enabled {
            self.fifo.push_back(raw);
        }
        enabled
    }
    /// Mark one transaction RAM entry and freeze the bank.
    pub fn capture(&mut self, bank: u8, direction: Direction, index: u8, record: [u32; 7]) -> bool {
        if !self.cfg.freeze
            || usize::from(bank) >= self.cfg.group.nodes().len()
            || index >= direction.depth()
        {
            return false;
        }
        let side = usize::from(direction == Direction::Write);
        self.regs[TMOUT_FRZ_STAT.offset / 4] |= 1 << bank;
        self.frozen
            .insert((side, u32::from(bank) << 16 | u32::from(index)), record);
        true
    }
    /// Inspect a register without consuming data.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        let o = reg.offset;
        if o == ERR_LOG_STAT.offset {
            return self.fifo.len() as u32;
        }
        if (ERR_LOG_INFO_0.offset..ERR_LOG_INFO_0.offset + 28).contains(&o) {
            return self
                .fifo
                .front()
                .map_or(0, |row| row[(o - ERR_LOG_INFO_0.offset) / 4]);
        }
        if (TMOUT_FRZ_STAT.offset..PRTCHK_START_ADDR_LOW.offset).contains(&o) && !self.cfg.freeze {
            return u32::MAX;
        }
        for (side, base) in [TMOUT_ID.offset, TMOUT_WR_ID.offset]
            .into_iter()
            .enumerate()
        {
            if (base..base + 28).contains(&o) {
                let point = self.regs[(base - 4) / 4];
                return self
                    .frozen
                    .get(&(side, point))
                    .map_or(0, |row| row[(o - base) / 4]);
            }
        }
        self.regs.get(o / 4).copied().unwrap_or(u32::MAX)
    }
    fn asserted(&self) -> bool {
        self.word(DBG_CTL) & 1 != 0
            && (!self.fifo.is_empty() || self.regs[TMOUT_FRZ_STAT.offset / 4] != 0)
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.word(Reg::new(o))
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, value: u32) {
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        if o == ERR_LOG_POP.offset {
            if value & 1 != 0 {
                self.fifo.pop_front();
            }
        } else if o == ERR_LOG_CLR.offset {
            if value & 1 != 0 {
                self.fifo.clear();
            }
        } else if o != ERR_LOG_STAT.offset && o != TMOUT_FRZ_STAT.offset {
            self.regs[o / 4] = value;
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && (self.asserted())
    }
}

//! The canoe PLL types and gates. Offsets and bits are written out here
//! instead of taken from the driver, so a wrong one in either shows.
use crate::{Action, Model, ModelConfig, Stall};
use qcom_cc::{
    Block,
    regs::CLK_OFF,
    tree::{Branch, Kind, Layout, Pll, Post, Source},
    wire::Multiplier,
};
const MODE: usize = 0x00;
const OPMODE: usize = 0x04;
const L: usize = 0x10;
const TAYCAN_ALPHA: usize = 0x14;
const TAYCAN_USER: usize = 0x18;
const RIVIAN_USER: usize = 0x14;
const RESET_N: u32 = 1 << 2;
const PCAL_NOT_DONE: u32 = 1 << 8;
const ACK: u32 = 1 << 13;
const LATCH: u32 = 1 << 14;
const LOCK: u32 = 1 << 31;
const TAYCAN_VOTE: u32 = 1 << 25;
/// State field of a gate whose NoC side is idle.
const NOC_ON: u32 = 2 << 28;
impl Model {
    /// Fixed PLLs come up configured and in vote mode, the others blank.
    pub(crate) fn evo_reset(&mut self, block: Block, p: Pll) {
        match p.layout {
            Layout::Taycan(trim) => {
                self.poke(p.base + MODE, PCAL_NOT_DONE);
                if trim.is_none() {
                    // The vendor source gives GPLL1 no rate. Any will do.
                    let hz = p.nominal.max(499_200_000);
                    let mult = Multiplier::below(hz).unwrap();
                    self.poke(p.base + L, 0x4444_0000 | mult.l);
                    self.poke(p.base + TAYCAN_ALPHA, u32::from(mult.alpha));
                    self.poke(p.base + TAYCAN_USER, TAYCAN_VOTE | 7);
                    self.act(block.pll_votes(), Action::Evo(p));
                }
            }
            _ => self.poke(p.base + MODE, 0),
        }
        self.act(p.base + MODE, Action::Evo(p));
        self.act(p.base + OPMODE, Action::Evo(p));
    }
    /// Preset the divider of a firmware-configured PLL.
    pub(crate) fn evo_post(&mut self, block: Block, post: Post) -> bool {
        let Kind::Pll(p) = block.clock(post.parent).unwrap().kind else {
            unreachable!()
        };
        if let Layout::Taycan(trim) = p.layout {
            if trim.is_none() {
                self.flag(p.base + TAYCAN_USER, 1 << 10, true);
            }
            return true;
        }
        false
    }
    pub(crate) fn evo_step(&mut self, p: Pll) {
        let mode = self.word(p.base + MODE);
        let user = match p.layout {
            Layout::Taycan(_) => self.word(p.base + TAYCAN_USER),
            _ => self.word(p.base + RIVIAN_USER),
        };
        let voted = matches!(p.layout, Layout::Taycan(_)) && user & TAYCAN_VOTE != 0;
        let run = if voted {
            let ModelConfig::Clock(block) = self.config() else {
                return;
            };
            self.word(block.pll_votes()) & (1 << p.vote.unwrap()) != 0
        } else {
            mode & RESET_N != 0
                && self.word(p.base + OPMODE) & 1 != 0
                && self.word(p.base + L) & 0xffff != 0
        };
        let locked = run && self.stall != Some(Stall::Lock);
        self.flag(p.base + MODE, LOCK, locked);
        if locked {
            self.flag(p.base + MODE, PCAL_NOT_DONE, false);
        }
        // The latch interface sleeps while the PLL is in reset.
        let latched = mode & (LATCH | RESET_N) == LATCH | RESET_N;
        let ack = latched && self.stall != Some(Stall::Latch);
        self.flag(p.base + MODE, ACK, ack);
    }
    /// A gate moved. On canoe, note one that opens on a dead source.
    pub(crate) fn gated(&mut self, g: Branch, open: bool) {
        let ModelConfig::Clock(block) = self.config() else {
            return;
        };
        let canoe = Block::CANOE.contains(&block);
        if canoe && open && !self.fed(block, g) {
            self.dead.push(g.offset);
        }
        let hidden = canoe && open && self.noc;
        self.flag(g.halt, CLK_OFF, !open || hidden);
        if canoe {
            self.flag(g.halt, 7 << 28, false);
            self.flag(g.halt, NOC_ON, hidden);
        }
    }
    fn fed(&self, block: Block, g: Branch) -> bool {
        for d in block.clocks() {
            if d.kind == Kind::Branch(g)
                && let Some(mem) = block.memory(d.id)
                && self.word(mem.ack) & mem.ack_mask == 0
            {
                return false;
            }
        }
        let mut next = g.parent;
        for _ in 0..4 {
            let Some(id) = next else { return true };
            if block.managed(id) {
                return true;
            }
            next = match block.clock(id).unwrap().kind {
                Kind::Pll(p) => return self.word(p.base + MODE) & LOCK != 0,
                Kind::Post(post) => Some(post.parent),
                Kind::Divider(div) => Some(div.parent),
                Kind::Branch(b) => b.parent,
                Kind::Root(r) => {
                    let sel = (self.word(r.cmd + 4) >> 8) & 7;
                    match r.parent(sel as u8) {
                        Ok(Source::Local(id)) => Some(id),
                        Ok(Source::Input(_)) => None,
                        Err(_) => return false,
                    }
                }
                Kind::Mux(_) => None,
                Kind::Unused => return false,
            };
        }
        false
    }
}

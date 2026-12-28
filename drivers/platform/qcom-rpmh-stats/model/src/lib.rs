//! Both windows, and the always-on processor that writes them when a
//! message asks for it.
#![forbid(unsafe_code)]
use core::future::{Future, ready};
use hw::{Diag, Instant, Kind, Sleep, Window};
use qcom_rpmh_stats::{
    Stats, Violators,
    regs::{DDR_ENTRY, DDR_MAGIC, DDR_MODES, MAGIC, SLEEP, VX_FLAGS, VX_LOG, VX_MODE},
};
use rpmh::aoss::Aoss;
use sim::{Ctx, Device, Presence, Sim, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Offset of the violator log in this model.
pub const LOG: usize = 0x1000;

/// Statistics for a mapping of this model.
pub fn stats<M: hw::Mmio>(m: M) -> Stats<Window<M>> {
    Stats::new(Window::new(m, 0))
}
/// Violator log for a mapping of this model.
pub fn violators<M: hw::Mmio>(m: M) -> Violators<Window<M>> {
    Violators::new(Window::new(m, LOG))
}
/// Entry of the DDR modes: name, count and ticks.
pub type Entry = (u32, u32, u64);
/// The device.
pub struct Model {
    presence: Presence,
    mem: BTreeMap<usize, u32>,
    modes: Vec<Entry>,
    /// Entries as they are after the next `freqsync`.
    pub fresh: Vec<Entry>,
    /// Answers to `drvs_ddr_votes`, `cx_vote` and `ddr_his`.
    pub answers: [Vec<u32>; 3],
    /// Records that change with every read, for this many reads.
    pub busy: u32,
    /// Messages, in order.
    pub messages: Vec<String>,
    /// Broken rules.
    pub violations: Vec<String>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new()
    }
}
impl Model {
    /// A phone that has slept a little.
    pub fn new() -> Self {
        let modes = vec![
            (0x00, 7, 1_000),
            (0x01, 3, 0x1_0000_0002),
            (547 << 16 | 0x103, 0, 0),
            (4761 << 16 | 0x10c, 0, 0),
        ];
        let mut fresh = modes.clone();
        fresh[2] = (547 << 16 | 0x103, 5, 900);
        let mut me = Self {
            presence: Presence::new(LOG + 0x400),
            mem: BTreeMap::from([(DDR_MAGIC.offset, MAGIC)]),
            modes: Vec::new(),
            fresh,
            answers: Default::default(),
            busy: 0,
            messages: Vec::new(),
            violations: Vec::new(),
        };
        for (i, name) in [b"aosd", b"cxsd", b"ddr "].into_iter().enumerate() {
            let k = i as u64 + 1;
            me.sleep(i, u32::from_le_bytes(*name), [9 * k, 1 << 33 | k, k << 32]);
        }
        me.publish(modes);
        me
    }
    /// Write a sleep record: count 4, then entry, exit and total.
    pub fn sleep(&mut self, i: usize, name: u32, times: [u64; 3]) {
        let words = [name, 4]
            .into_iter()
            .chain(times.iter().flat_map(|t| [*t as u32, (*t >> 32) as u32]));
        for (k, v) in words.enumerate() {
            self.poke(SLEEP.offset + 32 * i + 4 * k, v);
        }
    }
    /// Write the DDR modes.
    pub fn publish(&mut self, modes: Vec<Entry>) {
        self.poke(DDR_MODES.offset, modes.len() as u32);
        for (i, (name, count, ticks)) in modes.iter().enumerate() {
            let words = [*name, *count, *ticks as u32, (*ticks >> 32) as u32];
            for (k, v) in words.into_iter().enumerate() {
                self.poke(DDR_ENTRY.offset + 16 * i + 4 * k, v);
            }
        }
        self.modes = modes;
    }
    /// Write a violator log with its header and lines.
    pub fn log(&mut self, header: [u32; 2], lines: &[(u32, Vec<u8>)]) {
        self.poke(LOG + VX_MODE.offset, header[0]);
        self.poke(LOG + VX_FLAGS.offset, header[1]);
        let mut o = LOG + VX_LOG.offset;
        for (at, votes) in lines {
            self.poke(o, *at);
            o += 4;
            for four in votes.chunks(4) {
                let mut v = [0; 4];
                v[..four.len()].copy_from_slice(four);
                self.poke(o, u32::from_le_bytes(v));
                o += 4;
            }
        }
        if o < LOG + 0x400 {
            self.poke(o, 0);
        }
    }
    /// Set a raw word.
    pub fn poke(&mut self, offset: usize, v: u32) {
        self.mem.insert(offset, v);
    }
    fn take(&mut self, text: &str) {
        self.messages.push(text.into());
        let answer = match text {
            "{class: ddr, action: freqsync}" => {
                self.publish(self.fresh.clone());
                return;
            }
            "{class: ddr, res: drvs_ddr_votes}" => 0,
            "{class: misc_debug, res: cx_vote}" => 1,
            "{class: misc_debug, res: ddr_his}" => 2,
            t if t.starts_with("{class: lpm_mon, ") => return,
            t => {
                self.violations.push(format!("unknown message {t}"));
                return;
            }
        };
        let first = DDR_ENTRY.offset + 16 * self.modes.len();
        for (i, v) in self.answers[answer].clone().into_iter().enumerate() {
            self.poke(first + 4 * i, v);
        }
    }
}
/// The mailbox of a model.
pub struct Mailbox<'a> {
    sim: &'a Sim<Model>,
    /// Fail the next message.
    pub fail: Option<Kind>,
}
impl<'a> Mailbox<'a> {
    /// The mailbox of this model.
    pub fn new(sim: &'a Sim<Model>) -> Self {
        Self { sim, fail: None }
    }
}
impl Aoss for Mailbox<'_> {
    type Error = Kind;
    fn send<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        m: &[u8],
    ) -> impl Future<Output = Result<(), Kind>> {
        ready(self.fail.take().map_or_else(
            || {
                let text = String::from_utf8_lossy(m).into_owned();
                self.sim.with_device(|d, _| d.take(&text));
                Ok(())
            },
            Err,
        ))
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o == SLEEP.offset + 4 && self.busy > 0 {
            self.busy -= 1;
            *self.mem.entry(o).or_insert(0) += 1;
        }
        self.mem.get(&o).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        self.violations.push(format!("{v:#x} written to {o:#x}"));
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
        false
    }
    fn tick(&mut self, _: &mut Ctx) -> Option<Instant> {
        None
    }
}

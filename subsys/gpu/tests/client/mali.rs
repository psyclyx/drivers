//! Mali-G715: a group of queues for each client, which its fault ends, and
//! firmware that runs the groups side by side.
use super::{Gpu, PAGE, Work};
use gpu::{Fault, Point};
use hw::DmaBuffer;
use hw::time::us;
use mali_csf::sched::{Class, Report};
use mali_csf::{Config, Escalation, Rails};

#[path = "../../../../drivers/gpu/mali-csf/tests/common/mod.rs"]
mod common;
use common::{CACHED, ModelConfig, SHARED, World, asm};

/// `CACHE_FLUSH2`: clean and invalidate L2, load/store and other caches.
const EVERYTHING: u16 = 0x233;

pub(crate) struct Phone {
    w: World,
    clients: u32,
    /// Which client of the test is where in the embedder's list.
    names: Vec<(usize, u32)>,
}
pub(crate) struct Client {
    at: usize,
    name: u32,
}

impl Phone {
    /// Put the shader's description in the client's memory, and run it.
    fn shader(&mut self, c: &Client, job: asm::Job) -> Vec<u64> {
        let c = self.w.at(c.at);
        let at = 32 * (c.issued[0] % 32);
        c.shared.write_bytes(at as usize, &job.bytes());
        c.shared.sync_for_device(at as usize, 32);
        common::compute(SHARED + at)
    }
    /// Borrow the space of a client out of the list.
    fn with<T>(&mut self, c: &Client, f: impl FnOnce(&mut World, &mut common::Client) -> T) -> T {
        let mut taken = self.w.clients[c.at].take().unwrap();
        let r = f(&mut self.w, &mut taken);
        self.w.clients[c.at] = Some(taken);
        r
    }
}

impl Gpu for Phone {
    type Client = Client;
    type Memory = common::Dma;

    fn up() -> Self {
        let cfg = Config {
            // Shorter than the vendor's, for the test's sake.
            progress: 100 << 10,
            ..common::config()
        };
        Self {
            w: common::world_with(ModelConfig::default(), &cfg).up(),
            clients: 0,
            names: Vec::new(),
        }
    }
    fn client(&mut self) -> Client {
        let name = self.clients;
        self.clients += 1;
        let at = self.w.client(Class::Medium);
        self.names.push((at, name));
        Client { at, name }
    }
    fn map(&mut self, c: &mut Client, va: u64) -> Self::Memory {
        let page = common::zeroed(&self.w.sim, PAGE);
        self.with(c, |w, c| w.map(&mut c.space, va, &page, CACHED));
        page
    }
    fn unmap(&mut self, c: &mut Client, va: u64) {
        self.with(c, |w, c| {
            let r = w.c.unmap(&w.sim, &mut c.space, va, PAGE as u64);
            w.sim.run(r).unwrap();
        });
    }
    fn submit(&mut self, c: &mut Client, work: Work) -> Point {
        let job = |address, value, micros| asm::Job {
            address,
            value,
            micros,
            fault: 0,
        };
        let mut program = match work {
            Work::Copy { from, to } => common::copy(from, to),
            Work::Write { va, value } => self.shader(c, job(va, value, 20)),
            Work::Hang => self.shader(c, job(super::OUT, 0, asm::Job::FOREVER)),
        };
        // Results for the CPU are the stream's to flush, as in Linux.
        program.extend([
            asm::mov32(0, 0),
            asm::flush_cache2(EVERYTHING, 0, 0),
            asm::wait(asm::ALL_SCOREBOARDS),
        ]);
        Point {
            timeline: c.name,
            seqno: self.w.submit(c.at, 0, &program),
        }
    }
    fn doze(&mut self, micros: u64) {
        self.w.sim.advance(us(micros));
    }
    fn run(&mut self) {
        // A group's fault is its own: nothing here needs a reset.
        self.w.drain();
    }
    fn ended(&mut self) -> Vec<(Point, Option<Fault>)> {
        let mut all = Vec::new();
        for &(at, timeline) in &self.names {
            let c = self.w.at(at);
            let why = c.reports.iter().find_map(|r| match r {
                Report::Ended(f) => Some(*f),
                Report::Fault { .. } => None,
            });
            for (_, seqno, failed) in c.done.drain(..) {
                let fault = failed.then(|| why.expect("a failure has a cause"));
                all.push((Point { timeline, seqno }, fault));
            }
        }
        all
    }
    fn rest(&mut self) {
        self.w.suspend().unwrap();
        self.w.rails(false, false);
        self.w.rails(true, false);
        assert_eq!(self.w.resume(Rails::Lost), Ok(Escalation::Done));
    }
    fn retire(&mut self, c: Client) {
        self.names.retain(|n| n.1 != c.name);
        self.w.retire(c.at);
    }
    fn clean(&mut self) {
        self.w.clean();
    }
}

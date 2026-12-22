//! Adreno 619: one ring for everybody, and a fault that holds the bus until
//! the GPU has been reset.
use super::{Gpu, PAGE, Work};
use ::adreno::{Invalid, Outcome, Stream as Code};
use adreno_model::Stream;
use gpu::{Fault, Point};
use hw::time::us;

#[path = "../../../../drivers/gpu/adreno/tests/common/mod.rs"]
mod common;
use common::{Rig, Tlb, User, World};

/// The SMMU's banks have the ones below.
const FIRST_ASID: u16 = 0x10;

pub(crate) struct Phone {
    r: Rig<'static>,
    clients: u16,
    /// Faults that have been acted on.
    handled: usize,
}
pub(crate) struct Client {
    space: User,
    /// Where the next stream goes.
    code: u64,
}

impl Gpu for Phone {
    type Client = Client;
    type Memory = common::Dma;

    fn up() -> Self {
        // The rig borrows its world, and a test's may live as long as it.
        let s: &'static World = Box::leak(Box::new(common::world()));
        // Only a fault that stalls names its culprit for certain.
        s.with_device(|m, _| m.mmu.stall = true);
        Self {
            r: common::bring_up(s),
            clients: 0,
            handled: 0,
        }
    }
    fn client(&mut self) -> Client {
        let n = self.clients;
        self.clients += 1;
        Client {
            space: common::space(self.r.s, &self.r.q, FIRST_ASID + n, u32::from(n)),
            code: common::CODE,
        }
    }
    fn map(&mut self, c: &mut Client, va: u64) -> Self::Memory {
        self.r.map(&mut c.space, va, &[0; PAGE])
    }
    fn unmap(&mut self, c: &mut Client, va: u64) {
        let s = self.r.s;
        s.run(c.space.release(s, &mut Tlb(s), va, PAGE as u64))
            .unwrap()
            .unwrap();
    }
    fn submit(&mut self, c: &mut Client, work: Work) -> Point {
        let stream = match work {
            Work::Write { va, value } => Stream::new().shade(va, 1, value),
            Work::Copy { from, to } => Stream::new().copy(to, from),
            Work::Hang => Stream::new().stall(),
        };
        let code: Code = self.r.code(&mut c.space, c.code, &stream);
        c.code += PAGE as u64;
        loop {
            let r = &mut self.r;
            let point = r.q.submit(r.s, &r.bell, c.space.table(), &[code]);
            if let Ok(point) = point {
                return point;
            }
            // The ring is everybody's, and short.
            assert_eq!(point, Err(Invalid::Full.into()));
            r.s.advance(us(5));
            r.interrupt();
        }
    }
    fn doze(&mut self, micros: u64) {
        self.r.s.advance(us(micros));
    }
    fn run(&mut self) {
        while self.r.settle().is_err() {
            let new = self.r.faults.get(self.handled).copied();
            self.handled = self.r.faults.len();
            let (fault, whose) = match new {
                Some(f) => (f.fault(), Some(f.ttbr0)),
                None => (common::HANG, None),
            };
            self.r.recover(fault, whose, |_, _| true);
        }
    }
    fn ended(&mut self) -> Vec<(Point, Option<Fault>)> {
        let fault = |o| match o {
            Outcome::Done => None,
            Outcome::Failed(f) => Some(f),
            Outcome::Dropped => panic!("every space is still there"),
        };
        let all = self.r.outcomes();
        all.into_iter().map(|(p, o)| (p, fault(o))).collect()
    }
    fn rest(&mut self) {
        let s = self.r.s;
        s.run(self.r.gpu.stop(s, &mut self.r.q)).unwrap();
        self.r.down();
        common::power_up(s, self.r.kernel.table());
        self.r.start().unwrap();
    }
    fn retire(&mut self, c: Client) {
        // An idle GPU rests in the last space it ran.
        let done = self.r.submit(self.r.kernel.table(), &[]);
        self.r.settle().unwrap();
        assert_eq!(self.r.outcomes(), [(done, Outcome::Done)]);
        self.r.retire(c.space).map_err(drop).unwrap();
    }
    fn clean(&mut self) {
        self.r.clean();
    }
}

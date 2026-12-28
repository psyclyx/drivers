//! Random client behaviour against a ledger of buffers and data.
mod common;
use common::{Core, bring_up, cfg, clean, frame, open, run, session, world};
use hw::time::{ms, us};
use proptest::prelude::*;
use qcom_eva::{Error, Event, Id, Invalid, Job, Operation as Op, SCRATCH_WORDS};
use qcom_eva_model::{Model, Port as Provider, Power};
use sim::{Sim, SimMmio};
use std::collections::BTreeMap;

const CELLS: usize = 12;
const CELL: u32 = 256;

/// What the client knows: the value of each cell and who uses it.
#[derive(Default)]
struct Ledger {
    value: [u8; CELLS],
    readers: [u32; CELLS],
    writer: [bool; CELLS],
    jobs: BTreeMap<Job, (usize, usize)>,
    // Values a frame will write, in order of submission.
    planned: BTreeMap<Job, u8>,
}
impl Ledger {
    fn done(&mut self, event: Event) {
        let Event::Reply(r) = event else {
            panic!("{event:?}");
        };
        let (from, to) = self.jobs.remove(&r.job).expect("answered twice");
        self.readers[from] -= 1;
        self.writer[to] = false;
        let value = self.planned.remove(&r.job).unwrap();
        if r.error == 0 {
            self.value[to] = value;
        }
    }
}
type Eva<'a> = Core<'a, SimMmio<Model>>;
async fn act(
    s: &Sim<Model>,
    c: &mut Eva<'_>,
    id: Id,
    ledger: &mut Ledger,
    step: (u8, usize, usize),
) {
    let (action, a, b) = step;
    let at = |cell: usize| cell as u32 * CELL;
    let busy = Err(Error::Invalid(Invalid::Busy));
    match action {
        0..=3 if a != b => {
            let result = frame(s, c, id, at(a), at(b));
            let full = 2 * ledger.jobs.len() + 2 > common::LEASES;
            if full {
                assert_eq!(result, Err(Error::Invalid(Invalid::Capacity)));
            } else if ledger.writer[a] || ledger.writer[b] || ledger.readers[b] != 0 {
                assert_eq!(result, Err(Error::Invalid(Invalid::Busy)));
            } else {
                let job = result.unwrap();
                ledger.readers[a] += 1;
                ledger.writer[b] = true;
                ledger.planned.insert(job, ledger.value[a].wrapping_add(1));
                ledger.jobs.insert(job, (a, b));
            }
        }
        4 | 5 => {
            let data = [b as u8 * 16; CELL as usize];
            let result = c.instance_mut(id).unwrap().write(s, at(a), &data);
            if ledger.writer[a] || ledger.readers[a] != 0 {
                assert_eq!(result, busy);
            } else {
                result.unwrap();
                ledger.value[a] = data[0];
            }
        }
        6 => {
            let mut data = [0; CELL as usize];
            let result = c.instance(id).unwrap().read(s, at(a), &mut data);
            if ledger.writer[a] {
                assert_eq!(result, busy);
            } else {
                result.unwrap();
                assert_eq!(data, [ledger.value[a]; CELL as usize]);
            }
        }
        7 => {
            if let Some((from, event)) = c.poll(s).unwrap() {
                assert_eq!(from, id);
                ledger.done(event);
            }
        }
        8 => hw::Sleep::sleep(s, us(30 * b as u64)).await,
        9 if b == 0 => {
            c.execute(s, id, Op::Flush, |_, e| ledger.done(e))
                .await
                .unwrap();
            assert!(ledger.jobs.is_empty());
        }
        _ => {}
    }
    assert_eq!(c.instance(id).unwrap().in_use(), 2 * ledger.jobs.len());
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]
    #[test]
    fn the_client_never_sees_a_buffer_in_use(
        steps in prop::collection::vec((0..10_u8, 0..CELLS, 0..CELLS), 1..250)
    ) {
        let s = world();
        let mut scratch = [0; SCRATCH_WORDS];
        let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
        let mut power = Power::default();
        s.run_within(ms(5000), async {
            bring_up(&s, &mut c, &mut power).await.unwrap();
            let id = session(&s, &mut c).await.unwrap();
            let zero = [0; CELLS * CELL as usize];
            c.instance_mut(id).unwrap().write(&s, 0, &zero).unwrap();
            run(&s, &mut c, id, Op::Start).await.unwrap();
            let mut ledger = Ledger::default();
            for step in steps {
                act(&s, &mut c, id, &mut ledger, step).await;
            }
            c.execute(&s, id, Op::Stop, |_, e| ledger.done(e)).await.unwrap();
            for cell in 0..CELLS {
                act(&s, &mut c, id, &mut ledger, (6, cell, 0)).await;
            }
            run(&s, &mut c, id, Op::Close).await.unwrap();
            let mut provider = Provider { sim: &s, power: &mut power };
            c.stop(&s, &mut provider).await.unwrap();
            clean(&s);
        }).expect("bounded");
    }
}

//! Random client behaviour against a ledger of buffer ownership.
mod common;
use common::{Core, bring_up, cfg, clean, decoder, header, instance, open, run, slots, world};
use hw::time::{ms, us};
use proptest::prelude::*;
use qcom_iris::{
    Codec, Done, End, Event, Id, Operation as Op, Ownership, Port, SCRATCH_WORDS, Session, Setup,
    Span, Tag, Ticket,
};
use qcom_iris_model::{Item, Model, Port as Provider, Power};
use sim::{Sim, SimMmio};
use std::collections::{BTreeMap, BTreeSet};

/// Buffers the firmware owns and the picture each input makes.
#[derive(Default)]
struct Ledger {
    input: BTreeSet<u64>,
    output: BTreeSet<u64>,
    ready: Vec<(Port, Ticket)>,
    kept: Vec<Ticket>,
    pictures: BTreeMap<u64, [u8; 4]>,
    sent: u32,
    seen: Option<u64>,
    change: bool,
    drained: bool,
    ended: bool,
}
impl Ledger {
    fn note(&mut self, s: &Sim<Model>, c: &mut Core<'_, SimMmio<Model>>, id: Id, event: Event) {
        match event {
            Event::Input(done) => {
                assert!(self.input.remove(&done.ticket.generation()));
                self.ready.push((Port::Input, done.ticket));
            }
            Event::Output(done) => {
                assert!(self.output.remove(&done.ticket.generation()));
                self.ready.push((Port::Output, done.ticket));
                self.end(done.end);
                self.picture(s, c, id, &done);
            }
            Event::Settings(format) => {
                format.unwrap();
                self.change = true;
            }
            Event::End(end) => self.end(Some(end)),
            Event::Retired(ticket) => {
                // Or the client still holds the picture.
                self.kept.retain(|t| *t != ticket);
            }
            Event::Complete(_) | Event::Failed(_) => panic!("{event:?}"),
        }
    }
    fn end(&mut self, end: Option<End>) {
        self.ended |= end.is_some();
    }
    fn picture(&mut self, s: &Sim<Model>, c: &mut Core<'_, SimMmio<Model>>, id: Id, done: &Done) {
        if done.payload.len == 0 {
            return;
        }
        let time = done.tag.time_us;
        assert!(self.seen.is_none_or(|last| last < time), "out of order");
        self.seen = Some(time);
        let data = common::read(s, c, id, done.ticket, 4);
        assert_eq!(data, self.pictures[&time]);
    }
}
fn free(
    c: &mut Core<'_, SimMmio<Model>>,
    id: Id,
    port: Port,
    slots: u32,
    bytes: u32,
) -> Option<u32> {
    let mut view = c.session(id).unwrap();
    let frames = view.frames(port);
    let base = frames.state().arena().base();
    (0..slots).find(|n| frames.state().find(base + n * bytes).is_none())
}
async fn act(
    s: &Sim<Model>,
    c: &mut Core<'_, SimMmio<Model>>,
    id: Id,
    ledger: &mut Ledger,
    action: u8,
) {
    let [input, output] = slots(c.instance(id).unwrap().setup());
    match action {
        // Feed a picture, every fourth one a reference and every ninth with
        // new settings.
        0..=3 => {
            let Some(slot) = free(c, id, Port::Input, 4, input) else {
                return;
            };
            if ledger.drained {
                return;
            }
            ledger.sent += 1;
            let n = ledger.sent;
            let mut item = Item::picture(&n.to_le_bytes());
            item.reference = n.is_multiple_of(4);
            if n == 1 || n.is_multiple_of(9) {
                item.sequence = Some(header(160 + 16 * (n as u16 % 10), 128));
            }
            s.with_device(|m, _| m.script(id.raw(), item));
            ledger.pictures.insert(n.into(), n.to_le_bytes());
            let ticket = common::feed(s, c, id, slot, b"data", n.into()).unwrap();
            ledger.input.insert(ticket.generation());
        }
        4..=6 => {
            if !c.instance(id).unwrap().streaming(Port::Output) {
                return;
            }
            if let Some(slot) = free(c, id, Port::Output, 6, output) {
                let mut view = c.session(id).unwrap();
                let span = Span::new(slot * output, output);
                let ticket = view.frames(Port::Output).reserve(span, Tag::default());
                let ticket = ticket.unwrap();
                c.queue_output(s, id, ticket).unwrap();
                ledger.output.insert(ticket.generation());
            } else if let Some(ticket) = ledger.kept.pop() {
                let ticket = c.recycle(s, id, ticket).unwrap();
                ledger.output.insert(ticket.generation());
            }
        }
        7 | 8 => {
            for (port, ticket) in core::mem::take(&mut ledger.ready) {
                common::release(c, id, port, ticket);
                let mut view = c.session(id).unwrap();
                if view
                    .frames(port)
                    .state()
                    .frame(ticket)
                    .is_ok_and(|f| f.ownership == Ownership::Reference)
                {
                    ledger.kept.push(ticket);
                }
            }
        }
        9 => {
            let Some(ticket) = ledger.kept.last().copied() else {
                return;
            };
            c.retire(s, id, ticket).unwrap();
            while ledger.kept.contains(&ticket) {
                let (_, event) = c.wait_next(s).await.unwrap();
                ledger.note(s, c, id, event);
            }
        }
        10 => {
            let ready = {
                let i = c.instance(id).unwrap();
                i.streaming(Port::Output)
            };
            if ready && !ledger.change && !ledger.drained {
                let mut events = Vec::new();
                match c.issue(s, id, Op::Drain) {
                    Ok(()) => {}
                    // A change can be under way without its event.
                    Err(_) => return,
                }
                loop {
                    let (_, event) = c.wait_next(s).await.unwrap();
                    if event == Event::Complete(Op::Drain) {
                        break;
                    }
                    events.push(event);
                }
                for event in events {
                    ledger.note(s, c, id, event);
                }
                ledger.drained = true;
            }
        }
        _ => {}
    }
    // Let the firmware work, then follow what it wants.
    hw::Sleep::sleep(s, us(100)).await;
    while let Some((_, event)) = c.poll(s).unwrap() {
        ledger.note(s, c, id, event);
    }
    let streaming = c.instance(id).unwrap().streaming(Port::Output);
    if ledger.change && !streaming {
        run(s, c, id, Op::Start(Port::Output)).await.unwrap();
        ledger.change = false;
    } else if ledger.ended {
        // The firmware may add events while it resumes.
        let mut events = Vec::new();
        c.execute(s, id, Op::Resume, |_, e| events.push(e))
            .await
            .unwrap();
        ledger.ended = false;
        if ledger.change {
            ledger.change = false;
        } else {
            ledger.drained = false;
        }
        for event in events {
            ledger.note(s, c, id, event);
        }
    }
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]
    /// No buffer is lost, doubled or shown out of order.
    #[test]
    fn ownership_matches_the_ledger(actions in proptest::collection::vec(0u8..11, 1..120)) {
        let s = world();
        let mut scratch = [0; SCRATCH_WORDS];
        let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
        let mut power = Power::default();
        s.run_within(ms(5000), async {
            bring_up(&s, &mut c, &mut power).await.unwrap();
            let setup = Setup::Decode(decoder(Codec::Hevc));
            let id = c.register(&mut Some(instance(&s, setup))).unwrap();
            run(&s, &mut c, id, Op::Open).await.unwrap();
            run(&s, &mut c, id, Op::Start(Port::Input)).await.unwrap();
            let mut ledger = Ledger::default();
            for action in actions {
                act(&s, &mut c, id, &mut ledger, action).await;
                let mut view = c.session(id).unwrap();
                for (port, held) in [(Port::Input, &ledger.input), (Port::Output, &ledger.output)] {
                    let pending = view.frames(port).state().pending().count_ones();
                    assert_eq!(pending as usize, held.len());
                }
            }
            for port in [Port::Input, Port::Output] {
                if c.instance(id).unwrap().streaming(port) {
                    let mut events = Vec::new();
                    c.execute(&s, id, Op::Stop(port), |_, e| events.push(e)).await.unwrap();
                    for event in events {
                        ledger.note(&s, &mut c, id, event);
                    }
                }
            }
            assert!(ledger.input.is_empty() && ledger.output.is_empty());
            clean(&s);
            c.stop(&s, &mut Provider { sim: &s, power: &mut power }).await.unwrap();
                clean(&s);
        }).expect("bounded");
    }
}

//! One controller ends without a word, and the next goes on with a peer that has run all the time.
mod common;
use common::{TARGET, channel, world};
use hw::DmaBuffer;
use ipc::Packet;
use qcom_glink::{
    ChannelState, Controller, Error, Invalid, Slot, State,
    wire::{Command, HEADER},
};
use qcom_glink_model::Shared;
use qcom_smem::Item;

const ITEM: u16 = 510;
const SIZE: usize = 2 * 4 * (6 + 4 + 2 * 8);

fn item(w: &mut Shared) -> Item {
    w.s.run(w.memory.ensure(&w.s, TARGET, ITEM, SIZE)).unwrap()
}
fn bytes(w: &mut Shared, i: Item) -> Vec<u8> {
    let mut all = vec![0; i.len()];
    w.memory.memory().unwrap().read_bytes(i.offset(), &mut all);
    all
}
/// How often the peer has got this.
fn heard(w: &Shared, what: Command) -> usize {
    let same = |m: &qcom_glink_model::Message| m.command == what;
    w.s.with_device(|m, _| m.peer.log.iter().filter(|m| same(m)).count())
}
macro_rules! run {
    ($w:ident, $c:ident, $start:ident, |$i:ident| $body:block) => {{
        let mut storage = [[0; 64]; 3];
        let mut slots = storage.each_mut().map(|b| Slot::new(b));
        let mut channels = [channel(b"test", &mut slots)];
        let mut $c = Controller::new($w.bell(), common::fast(), &mut channels).unwrap();
        let $i = item(&mut $w);
        assert_eq!(
            Controller::<sim::SimMmio<qcom_glink_model::Model>, 8>::kept_size(1),
            SIZE
        );
        $c.keep_in($i).unwrap();
        $w.s.run($c.$start(&$w.s, &mut $w.memory, TARGET)).unwrap();
        $body
    }};
}
macro_rules! first {
    ($w:ident, |$c:ident, $i:ident| $body:block) => {
        run!($w, $c, start_smem, |$i| {
            $w.s.run($c.wait_fifo(&$w.s, &mut $w.memory)).unwrap();
            $w.connect(&mut $c, 0);
            $body
        })
    };
}
macro_rules! next {
    ($w:ident, |$c:ident| $body:block) => {
        run!($w, $c, resume_smem, |_i| {
            assert_eq!($c.state(), State::Ready);
            assert_eq!($c.channel(0).unwrap().state(), ChannelState::Ready);
            $body
        })
    };
}
macro_rules! talk {
    ($w:ident, $c:ident, $what:expr) => {{
        let mut got = [0; 64];
        let memory = $w.memory.memory().unwrap();
        let mut port = $c.port(&$w.s, memory, 0).unwrap();
        let bound = common::fast().timeouts.send;
        $w.s.run(ipc::send(&mut port, &$w.s, $what, bound)).unwrap();
        let n =
            $w.s.run(ipc::recv(&mut port, &$w.s, &mut got, bound))
                .unwrap();
        assert_eq!(&got[..n], $what);
        $w.drain(&mut $c);
    }};
}

#[test]
fn the_next_one_goes_on() {
    let mut w = world();
    first!(w, |c, _i| {
        for n in 0..9 {
            talk!(w, c, &[n; 20]);
        }
    });
    for round in 0..40 {
        next!(w, |c| {
            assert!(c.generation() > 0);
            for n in 0..round % 4 {
                talk!(w, c, &[n; 33]);
            }
        });
    }
    // It has not heard that anybody was new.
    for once in [Command::Version, Command::Open, Command::OpenAck] {
        assert_eq!(heard(&w, once), 1, "{once:?}");
    }
    assert_eq!(heard(&w, Command::Close), 0);
}
/// It ends right after a frame has gone out, before that is kept.
#[test]
fn what_went_out_last_is_in_the_ring() {
    let mut w = world();
    first!(w, |c, i| {
        talk!(w, c, b"one");
        let credits = c.channel(0).unwrap().credits();
        w.s.with_device(|m, _| m.peer.paused = true);
        let before = bytes(&mut w, i);
        let memory = w.memory.memory().unwrap();
        assert!(c.port(&w.s, memory, 0).unwrap().try_send(b"two").unwrap());
        memory.write_bytes(i.offset(), &before);
        assert_eq!(c.channel(0).unwrap().credits(), credits - 1);
        drop(c);
        next!(w, |c| {
            assert_eq!(c.channel(0).unwrap().credits(), credits - 1);
            w.s.with_device(|m, _| m.peer.paused = false);
            // First comes the answer to the one before.
            let mut got = [0; 64];
            let memory = w.memory.memory().unwrap();
            let mut port = c.port(&w.s, memory, 0).unwrap();
            let bound = common::fast().timeouts.send;
            w.s.run(ipc::send(&mut port, &w.s, b"three", bound))
                .unwrap();
            for what in [&b"two"[..], b"three"] {
                let n = w.s.run(ipc::recv(&mut port, &w.s, &mut got, bound));
                assert_eq!(&got[..n.unwrap()], what);
            }
            w.drain(&mut c);
            talk!(w, c, b"four");
        });
    });
}
/// It ends with a message that is taken and not kept, and with one that nobody has read.
#[test]
fn what_came_last_goes_back() {
    let mut w = world();
    first!(w, |c, i| {
        talk!(w, c, b"one");
        let before = bytes(&mut w, i);
        w.post(&qcom_glink_model::Message::data(49, 1, true, b"new", 0));
        w.drain(&mut c);
        assert_eq!(c.channel(0).unwrap().pending(), Some(3));
        w.memory.memory().unwrap().write_bytes(i.offset(), &before);
        drop(c);
        next!(w, |c| {
            w.drain(&mut c);
            // Once more from the ring.
            assert_eq!(c.channel(0).unwrap().pending(), Some(3));
        });
        // Kept now, and still unread.
        next!(w, |c| {
            w.drain(&mut c);
            assert_eq!(c.channel(0).unwrap().pending(), None);
            for n in 0..9 {
                talk!(w, c, &[n; 50]);
            }
        });
    });
}
#[test]
fn half_a_copy_does_not_count() {
    let mut w = world();
    first!(w, |c, i| {
        talk!(w, c, b"one");
        let all = bytes(&mut w, i);
        drop(c);
        for copy in 0..2 {
            for at in (0..SIZE / 2).step_by(4) {
                let mut bad = all.clone();
                bad[copy * SIZE / 2 + at] ^= 0x10;
                let memory = w.memory.memory().unwrap();
                memory.write_bytes(i.offset(), &bad);
                let tail = w.desc.offset() + HEADER;
                let before = memory.read_u32_le(tail);
                next!(w, |c| {
                    w.drain(&mut c);
                });
                w.memory.memory().unwrap().write_u32_le(tail, before);
            }
        }
    });
}
#[test]
fn nothing_kept_is_no_edge() {
    let mut w = world();
    let mut storage = [0; 64];
    let mut slots = [Slot::new(&mut storage)];
    let mut channels = [channel(b"test", &mut slots)];
    let mut c = Controller::new(w.bell(), common::fast(), &mut channels).unwrap();
    let i = item(&mut w);
    c.keep_in(i).unwrap();
    let done = w.s.run(c.resume_smem(&w.s, &mut w.memory, TARGET));
    assert_eq!(done, Err(Error::Invalid(Invalid::State)));
    assert_eq!(heard(&w, Command::Version), 0);
}

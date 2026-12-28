//! Send contract and future sizes on a thread-safe packet endpoint.
mod common;
use audioreach::prm::{Resource, clock};
use common::{Memory, PLAYBACK, PULL, RING, WRITE, config, settings};
use hw::{NopHal, dma::HostDma, testing::assert_send};
use q6apm::{BitClock, Direction, Graph, Layout, SharedStream, Stream, Votes};
use sim::DMA_BASE;
#[test]
fn send() {
    let h = NopHal;
    let mut queue = ipc_model::Queue::new(2, 2048);
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    let mut c = c.bind(&mut queue);
    let buf = |n| HostDma::new([0; 4096], DMA_BASE.offset(n));
    let mut graph = Graph::<2>::new(PLAYBACK).unwrap();
    let ring = Graph::<1>::new(RING).unwrap();
    let mut pcm = Stream::<_, 4>::new(buf(0), WRITE, Direction::Playback, 512, 4).unwrap();
    let mut shared = SharedStream::new(buf(4096), buf(8192), PULL, Direction::Playback).unwrap();
    let mut votes = Votes::<4>::new();
    let bit = BitClock::new(clock::PRI_MI2S_IBIT, 44100, 16, true).unwrap();
    macro_rules! check {
        ($($name:literal => $f:expr;)*) => {$({
            let f = $f;
            assert_send(&f);
            println!("{} {}", $name, size_of_val(&f));
        })*};
    }
    let values = settings();
    let layout = Layout {
        bytes: 4096,
        frame: 4,
        rate: 48000,
    };
    check! {
        "start" => c.start(&h);
        "close all" => c.close_all(&h);
        "open" => graph.open(&h, &mut c);
        "set" => graph.set(&h, &mut c, &values);
        "prepare" => graph.prepare(&h, &mut c);
        "drain" => graph.drain(&h, &mut c, WRITE);
        "map" => pcm.open(&h, &mut c);
        "flush" => pcm.flush(&h, &mut c, &mut graph);
        "unmap" => pcm.close(&h, &mut c, &graph);
        "ring open" => shared.open(&h, &mut c, &ring, layout);
        "ring close" => shared.close(&h, &mut c, &ring);
        "vote" => votes.acquire(&h, &mut c, Resource::Awake);
        "i2s" => votes.acquire_i2s(&h, &mut c, bit);
    }
}

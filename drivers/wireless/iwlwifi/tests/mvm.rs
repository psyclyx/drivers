//! The op mode against the model's 8265 firmware: both images, the
//! device's memory, scans, joining with keys, frames both ways, leaving,
//! and starting again after a failure. The model counts what a firmware
//! would assert on as violations; every test ends without one.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use iwlwifi::ctrl::State;
use iwlwifi::mvm::cmd::Ba;
use iwlwifi::mvm::op::{
    AUX_QUEUE, Associate, Ht, Join, Key, KeyUse, MANAGEMENT_QUEUE, Mvm, News, Packet, Step,
    data_queue,
};
use iwlwifi::queue::txq::{TX_SLOT, TxQueue};
use iwlwifi::regs::IWL;
use iwlwifi::{Error, Fault, FwFile};
use iwlwifi_model::{Fault as Break, ModelConfig, Network, OpMode};
use probe::audit;

const AP: [u8; 6] = [4, 0, 0, 0, 0, 9];
const ME: [u8; 6] = [2, 0, 0, 0, 0, 1];

type Op = Mvm<sim::SimMmio<iwlwifi_model::IwlModel>, Dma>;

/// What the tests remember of the news.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Heard {
    Step(Step),
    Frame(Vec<u8>, Option<(u8, u64)>, i8),
    Sent(u16, u8, bool),
    Scanned(u32, bool),
    Silent,
    Other(String),
}

struct Rig {
    sim: S,
    op: Op,
    fw: Vec<u8>,
    dram: Dma,
    body: Dma,
    heard: Vec<Heard>,
}

fn note(heard: &mut Vec<Heard>, n: &News<'_>) {
    heard.push(match n {
        News::Step(s) => Heard::Step(*s),
        News::Frame(f) => Heard::Frame(f.bytes.to_vec(), f.cipher, f.phy.strongest()),
        News::Sent { queue, index, good } => Heard::Sent(*queue, *index, *good),
        News::Scanned { uid, aborted } => Heard::Scanned(*uid, *aborted),
        News::Silent => Heard::Silent,
        n => Heard::Other(format!("{n:?}")),
    });
}

/// Run an operation of the op mode, remembering the news.
macro_rules! run {
    ($r:expr, $op:ident ( $($a:expr),* )) => {{
        let Rig { sim, op, heard, .. } = &mut $r;
        let sim = &*sim;
        sim.run(op.$op(sim, $($a,)* &mut |n| note(heard, &n)))
    }};
}

impl Rig {
    fn new(m: ModelConfig) -> Self {
        Self::over(world(m))
    }

    fn over(mut w: World) -> Self {
        let mac = w.ctrl.config().mac;
        let mut qs = Vec::new();
        for qid in [AUX_QUEUE, MANAGEMENT_QUEUE, data_queue(0), data_queue(7)] {
            let q = TxQueue::new(
                w.ctrl.mmio_handle(),
                w.sim.alloc(Txq::tfd_bytes(mac, 256), 4096),
                w.sim.alloc(256 * TX_SLOT, 4096),
                w.bc[usize::from(qid)].take().unwrap(),
                256,
                mac,
            )
            .unwrap();
            qs.push((qid, q));
        }
        let World {
            sim,
            ctrl,
            fw,
            dram,
            ..
        } = w;
        let mut op = Mvm::new(
            ctrl,
            sim.alloc(Op::PHY_DB_BYTES, 4096),
            sim.alloc(Op::SCAN_BYTES, 4096),
        )
        .unwrap();
        for (qid, q) in qs {
            op.give(qid, q).unwrap();
        }
        let body = sim.alloc(4096, 4096);
        Self {
            sim,
            op,
            fw: fw.file,
            dram,
            body,
            heard: Vec::new(),
        }
    }

    fn start(&mut self) -> Result<(), Error> {
        let Self {
            sim,
            op,
            fw,
            dram,
            heard,
            ..
        } = self;
        let file = FwFile::parse(fw, true).unwrap();
        let sim = &*sim;
        sim.run(op.start(sim, &file, dram, &mut |n| note(heard, &n)))
    }

    fn poll(&mut self) {
        let Self { sim, op, heard, .. } = self;
        while op.poll(&*sim, &mut |n| note(heard, &n)).unwrap() {}
    }

    fn take(&mut self) -> Vec<Heard> {
        core::mem::take(&mut self.heard)
    }

    fn clean(&self) {
        self.sim.with_device(|d, _| {
            assert_eq!(d.stats().violations, Vec::<&str>::new());
        });
        let t = self.sim.records();
        assert_eq!(audit::fences(&t, IWL).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, IWL).collect::<Vec<_>>(), []);
    }

    fn air(&self, frame: &[u8], deciphered: bool) {
        self.sim
            .with_device(|d, cx| d.receive(cx, 36, -50, frame, deciphered));
    }

    fn body(&mut self, b: &[u8]) -> Segment {
        self.body.write_bytes(0, b);
        self.body.sync_for_device(0, b.len());
        Segment::new(self.body.bus_addr(), b.len() as u32)
    }

    /// Started, with an interface.
    fn ready(m: ModelConfig) -> Self {
        let mut r = Self::new(m);
        r.start().unwrap();
        run!(r, add_interface(ME)).unwrap();
        r.take();
        r
    }

    fn join(&mut self) {
        let j = Join {
            bssid: AP,
            channel: 36,
            interval: 100,
            basic: 0x150,
            legacy: 0xff0,
        };
        run!(*self, join(j)).unwrap();
        self.poll();
        assert!(self.sim.with_device(|d, _| d.protected()));
    }

    /// Joined, associated, with keys and authorized.
    fn linked(m: ModelConfig) -> Self {
        let mut r = Self::ready(m);
        r.join();
        run!(r, associate(terms())).unwrap();
        run!(r, up()).unwrap();
        for k in [key(KeyUse::Pairwise, 0), key(KeyUse::Group, 1)] {
            run!(r, set_key(k)).unwrap();
        }
        run!(r, authorize()).unwrap();
        r.take();
        r
    }
}

fn terms() -> Associate {
    Associate {
        aid: 1,
        legacy: 0xff0,
        qos: true,
        ht: Some(Ht {
            mcs: [0xff; 2],
            sgi: true,
            ldpc: true,
            stbc: false,
            factor: 3,
            density: 5,
        }),
        cts_protection: false,
        ht_protection: false,
        short_preamble: false,
        short_slot: true,
        tids: 1 | 1 << 7,
    }
}

fn key(usage: KeyUse, id: u8) -> Key {
    Key {
        usage,
        id,
        key: [id + 1; 16],
        pn: 0,
        mfp: true,
    }
}

fn beacon() -> Vec<u8> {
    Network::new(AP, b"home", 36, -50).beacon
}

fn air() -> ModelConfig {
    ModelConfig::ac8265(vec![
        Network::new(AP, b"home", 36, -50),
        Network::new([4, 0, 0, 0, 0, 7], b"other", 1, -70),
    ])
}

#[test]
fn both_images_run_and_the_device_is_known() {
    let mut r = Rig::new(air());
    r.start().unwrap();
    let steps: Vec<Heard> = r
        .take()
        .into_iter()
        .filter(|h| matches!(h, Heard::Step(_)))
        .collect();
    assert_eq!(
        steps,
        [
            Step::InitAlive,
            Step::NvmRead,
            Step::Calibrated(18),
            Step::Alive,
            Step::Ready
        ]
        .map(Heard::Step)
    );
    assert_eq!(r.op.mac(), ME);
    assert_eq!(r.op.antennas(), (3, 3));
    assert_eq!(r.op.country(), *b"00");
    let (active, passive): (Vec<_>, Vec<_>) = r.op.channels().partition(|(_, f)| !f.passive());
    assert_eq!(
        passive.iter().map(|c| c.0).collect::<Vec<_>>(),
        [12, 13, 14]
    );
    assert_eq!(active.len(), 48);
    r.sim.with_device(|d, _| assert_eq!(d.stats().boots, 2));
    r.clean();
}

#[test]
fn a_scan_hears_the_networks_of_its_channels() {
    let mut r = Rig::ready(air());
    run!(r, scan(7, &[1, 6, 36], &[b""], &[])).unwrap();
    r.poll();
    let h = r.take();
    let heard: Vec<i8> = h
        .iter()
        .filter_map(|h| match h {
            Heard::Frame(f, None, s) if f[0] == 0x80 => Some(*s),
            _ => None,
        })
        .collect();
    assert_eq!(heard, [-50, -70]);
    assert_eq!(h.last(), Some(&Heard::Scanned(7, false)));
    assert_eq!(r.op.scanning(), None);
    run!(r, scan(8, &[6], &[b"home"], &[])).unwrap();
    r.poll();
    assert_eq!(r.take(), [Heard::Scanned(8, false)]);
    r.clean();
}

#[test]
fn a_scan_is_ended_early() {
    let mut m = air();
    m.op_mode = Some(OpMode {
        endless_scans: true,
        ..m.op_mode.unwrap()
    });
    let mut r = Rig::ready(m);
    run!(r, scan(7, &[149], &[], &[])).unwrap();
    r.poll();
    assert_eq!(r.take(), []);
    assert!(run!(r, scan(8, &[149], &[], &[])).is_err());
    run!(r, abort_scan()).unwrap();
    r.poll();
    assert_eq!(r.take(), [Heard::Scanned(7, true)]);
    run!(r, abort_scan()).unwrap();
    r.clean();
}

#[test]
fn the_first_beacon_ends_the_protected_time() {
    let mut r = Rig::ready(air());
    r.join();
    run!(r, associate(terms())).unwrap();
    run!(r, up()).unwrap();
    // Not heard yet: the channel stays ours and the firmware waits.
    r.sim
        .with_device(|d, _| assert!(d.protected() && !d.associated()));
    r.air(&beacon(), false);
    r.poll();
    r.poll();
    r.sim
        .with_device(|d, _| assert!(!d.protected() && d.associated()));
    r.clean();
}

#[test]
fn an_access_point_never_heard_is_silent() {
    let mut r = Rig::ready(air());
    r.join();
    run!(r, associate(terms())).unwrap();
    run!(r, up()).unwrap();
    r.take();
    r.sim.with_device(iwlwifi_model::IwlModel::end_protection);
    r.poll();
    assert_eq!(r.take(), [Heard::Silent]);
    r.clean();
}

#[test]
fn management_frames_go_before_there_is_an_association() {
    let mut r = Rig::ready(air());
    r.join();
    let mut h = [0u8; 24];
    h[0] = 0xb0;
    h[4..10].copy_from_slice(&AP);
    h[10..16].copy_from_slice(&ME);
    h[16..22].copy_from_slice(&AP);
    let body = r.body(&[0, 0, 1, 0, 0, 0]);
    let sent =
        r.op.send_management(&r.sim, &h, [0, 0], body, false)
            .unwrap();
    assert_eq!(sent, (MANAGEMENT_QUEUE, 0));
    assert!(
        r.op.send_management(&r.sim, &h, [0, 0], body, true)
            .is_err()
    );
    r.take();
    r.poll();
    assert_eq!(r.take(), [Heard::Sent(MANAGEMENT_QUEUE, 0, true)]);
    r.sim.with_device(|d, _| {
        let (q, cmd, body) = d.stats().frames.last().unwrap();
        assert_eq!((*q, &body[..]), (MANAGEMENT_QUEUE, &[0, 0, 1, 0, 0, 0][..]));
        assert_eq!(cmd[56..80], h);
        // 6 Mbit/s, the lowest basic rate of this band.
        assert_eq!(cmd[12], 13);
    });
    r.clean();
}

#[test]
fn frames_go_enciphered_and_come_back_open() {
    let mut r = Rig::linked(air());
    let body = r.body(b"hello there");
    for n in 0..300u32 {
        let p = Packet {
            to: [6; 6],
            from: ME,
            ethertype: [8, 0],
            body,
            tid: if n % 5 == 0 { 7 } else { 0 },
            port: false,
        };
        let (q, i) = r.op.send(&r.sim, &p).unwrap();
        r.poll();
        assert!(r.take().contains(&Heard::Sent(q, i, true)), "{n}");
    }
    assert_eq!(r.op.in_flight(), 0);
    // Every try succeeded: the table climbed off the lowest rate.
    assert!(r.op.speed().unwrap() > 540, "{:?}", r.op.speed());

    let mut f = vec![0x88, 0x42, 0, 0];
    f.extend(ME);
    f.extend(AP);
    f.extend([6; 6]);
    f.extend([0x10, 0, 0, 0]);
    let mut plain = f.clone();
    f.extend([9, 0, 0, 0x20, 0, 0, 0, 0]);
    f.extend(b"\xaa\xaa\x03\0\0\0\x08\0answer");
    plain.extend(b"\xaa\xaa\x03\0\0\0\x08\0answer");
    f.extend([0xee; 8]);
    r.air(&f, true);
    // The same once more: a retry that was not needed.
    f[1] |= 0x08;
    r.air(&f, true);
    // Under no key of ours.
    f[22] = 0x20;
    r.air(&f, false);
    r.poll();
    let h = r.take();
    assert_eq!(h[0], Heard::Frame(plain, Some((0, 9)), -50));
    assert_eq!(h[1..], [Heard::Other("Dropped(NoKey)".into())]);
    r.clean();
}

#[test]
fn a_deaf_access_point_brings_the_rate_down() {
    let mut r = Rig::linked(air());
    let body = r.body(b"x");
    let p = Packet {
        to: [6; 6],
        from: ME,
        ethertype: [8, 0],
        body,
        tid: 0,
        port: false,
    };
    let send = |r: &mut Rig, n: usize| {
        for _ in 0..n {
            r.op.send(&r.sim, &p).unwrap();
            r.poll();
        }
    };
    send(&mut r, 200);
    let fast = r.op.speed().unwrap();
    r.take();
    r.sim.with_device(|d, _| d.set_deaf(true));
    send(&mut r, 200);
    assert!(r.op.speed().unwrap() < fast);
    assert!(matches!(r.take()[0], Heard::Sent(_, _, false)));
    r.clean();
}

#[test]
fn every_beacon_comes_when_all_are_wanted() {
    let mut r = Rig::linked(air());
    let filters = |r: &Rig| r.sim.with_device(|d, _| d.filters());
    // Wanted before the first one came, and that one does not change it.
    run!(r, every_beacon(true)).unwrap();
    r.air(&beacon(), false);
    r.poll();
    r.poll();
    assert!(!filters(&r));
    run!(r, power_save(true)).unwrap();
    assert!(!filters(&r));
    run!(r, every_beacon(false)).unwrap();
    assert!(filters(&r));
    run!(r, leave()).unwrap();
    assert!(!filters(&r));
    assert!(run!(r, every_beacon(true)).is_err());
    r.clean();
}

#[test]
fn a_block_ack_session_is_told_and_ended() {
    let mut r = Rig::linked(air());
    let start = Ba::Start {
        tid: 0,
        ssn: 5,
        window: 64,
    };
    assert!(r.op.block(&r.sim, 0, start).unwrap());
    assert!(r.op.block(&r.sim, 0, Ba::Stop(0)).unwrap());
    r.poll();
    r.sim.with_device(|d, _| {
        let c = &d.stats().commands;
        let last: Vec<_> = c[c.len() - 2..].iter().map(|c| (c.1, c.2[17])).collect();
        assert_eq!(last, [(0x18, 1 << 3), (0x18, 1 << 4)]);
    });
    r.clean();
}

#[test]
fn leaving_takes_everything_back_and_joining_works_again() {
    let mut r = Rig::linked(air());
    r.air(&beacon(), false);
    r.poll();
    run!(r, power_save(true)).unwrap();
    for _ in 0..3 {
        run!(r, leave()).unwrap();
        r.sim.with_device(|d, _| {
            assert_eq!(d.stations(), [1]);
            assert_eq!(d.keys(), 0);
            assert!(!d.associated() && !d.protected());
        });
        assert!(r.op.joined().is_none());
        r.join();
        run!(r, associate(terms())).unwrap();
        run!(r, up()).unwrap();
        run!(r, set_key(key(KeyUse::Pairwise, 0))).unwrap();
        run!(r, set_key(key(KeyUse::Management, 4))).unwrap();
        run!(r, authorize()).unwrap();
        assert_eq!(r.sim.with_device(|d, _| d.keys()), 2);
    }
    run!(r, remove_interface()).unwrap();
    r.clean();
}

#[test]
fn a_dead_firmware_is_started_again() {
    let mut r = Rig::linked(air());
    r.sim
        .with_device(|d, cx| d.inject(cx, Break::MuteCommands(1)));
    assert!(run!(r, scan(1, &[1], &[], &[])).is_err());
    assert_eq!(r.op.ctrl.state(), State::Failed);
    r.start().unwrap();
    assert!(r.op.joined().is_none());
    run!(r, add_interface(ME)).unwrap();
    r.join();
    r.clean();
}

#[test]
fn a_switched_off_radio_is_said_to_be() {
    let mut m = air();
    m.rfkill = true;
    let mut r = Rig::new(m);
    assert_eq!(r.start(), Err(Error::Device(Fault::RfKill)));
}

#[test]
fn a_device_without_its_memory_is_refused() {
    let mut m = air();
    m.op_mode.as_mut().unwrap().nvm.retain(|s| s.0 != 12);
    let mut r = Rig::new(m);
    assert_eq!(r.start(), Err(Error::Device(Fault::Nvm("PHY_SKU"))));
}

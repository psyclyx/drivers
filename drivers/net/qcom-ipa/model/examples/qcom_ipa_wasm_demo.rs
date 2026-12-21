//! Boot the synthetic IPA, deliver an exception and drain the pipeline.
use hw::ByteSource;
use qcom_gsi::Slot;
use qcom_ipa::Buffer;
use qcom_ipa_model::fixture::{self as f, LAN, UP};
fn main() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    s.with_device(|m, cx| assert!(m.receive(cx, UP, LAN, b"datagram", None, None)));
    let done = lan.poll(&s).unwrap().unwrap();
    let format = pipes[1].local().unwrap().format(LAN).unwrap();
    let record = lan
        .frame(done.slot)
        .unwrap()
        .records(format)
        .next()
        .unwrap()
        .unwrap();
    assert!(record.status.deliver(LAN));
    let mut bytes = [0; 8];
    record.packet.read_into(0, &mut bytes);
    assert_eq!(&bytes, b"datagram");
    lan.post(&s, 0, done.slot).unwrap();
    s.run(c.drain(&s, &mut cmd, &mut lan, 100, |_| {})).unwrap();
    println!("received {} bytes, tag 100 drained", bytes.len());
    s.run(c.quiesce(&s)).unwrap();
    s.run(g.release(&s, lan.queue_mut())).unwrap();
    assert_eq!(lan.cancelled().unwrap(), Some(0));
    s.run(g.release(&s, cmd.queue_mut())).unwrap();
    g.shutdown(&s).unwrap();
    c.shutdown(&s).unwrap();
}

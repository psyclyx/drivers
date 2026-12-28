//! Bounds of the packet arithmetic and the message parser.
use crate::{
    Feature, Invalid,
    packet::{
        DESCRIPTOR, HEADER, MAX_BUFFERS, MAX_CONCURRENCY, Message, PACKET_WORDS, header, id, layout,
    },
    session::Setup,
};

/// Accepted descriptions lie inside a packet of legal length.
#[kani::proof]
fn descriptions_stay_inside_the_packet() {
    let [payload, at, buffers]: [usize; 3] = [kani::any(), kani::any(), kani::any()];
    match layout(payload, at, buffers) {
        Ok(total) => {
            assert!(total >= HEADER && total <= PACKET_WORDS);
            assert!(buffers <= MAX_BUFFERS);
            assert!(buffers == 0 || at + buffers * DESCRIPTOR <= payload);
        }
        Err(e) => assert!(e == Invalid::Packet),
    }
}
/// The header carries both 64-bit numbers in full.
#[kani::proof]
fn header_keeps_every_number() {
    let words: usize = kani::any();
    kani::assume(words <= PACKET_WORDS);
    let (job, transaction): (u64, u64) = (kani::any(), kani::any());
    let h = header(
        kani::any(),
        kani::any(),
        words,
        job,
        transaction,
        kani::any(),
    );
    assert!(h[0] as usize == 4 * words);
    assert!(u64::from(h[8]) | u64::from(h[9]) << 32 == job);
    assert!(u64::from(h[10]) | u64::from(h[11]) << 32 == transaction);
    assert!(h[3] == 0 && h[12] == 0 && h[13] == 0 && h[15] == 0);
}
/// Any message either parses or fails, without a read past its end.
#[kani::proof]
#[kani::unwind(21)]
fn any_message_parses_or_fails() {
    let words: [u32; 20] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= words.len());
    match Message::parse(&words[..len]) {
        Ok(Message::Reply { session, reply }) => {
            assert!(len > HEADER && session == words[2]);
            assert!(reply.error == words[HEADER] && reply.stream == words[14]);
            assert!(reply.job.raw() as u32 == words[8]);
        }
        Ok(Message::Done { code, error, .. }) => {
            assert!(len >= 4 && error == words[3]);
            assert!(code != id::MSG_START || len >= 14);
            assert!(code != id::MSG_SET_BUFFERS || len >= 15);
        }
        Ok(Message::SessionError { error, .. }) => {
            assert!(error != id::ERR_INVALID_SCALE && error != id::ERR_UPSCALE);
        }
        _ => {}
    }
}
/// The scratch memory grows with the concurrency and never overflows.
#[kani::proof]
fn scratch_memory_is_bounded() {
    let setup = Setup {
        functions: kani::any(),
        priority: kani::any(),
        concurrency: kani::any(),
    };
    match setup.scratch_bytes() {
        Ok(bytes) => {
            assert!(setup.concurrency >= 1 && setup.concurrency <= MAX_CONCURRENCY);
            assert!(bytes % 4096 == 0 && bytes <= 3_276_800);
            assert!(bytes >= 204_800 * u32::from(setup.concurrency));
        }
        Err(_) => assert!(setup.concurrency == 0 || setup.concurrency > MAX_CONCURRENCY),
    }
}
/// No two functions share a command, and the ranges stay apart.
#[kani::proof]
fn functions_have_their_own_commands() {
    let [a, b]: [usize; 2] = [kani::any(), kani::any()];
    kani::assume(a < Feature::ALL.len() && b < Feature::ALL.len());
    let [x, y] = [Feature::ALL[a], Feature::ALL[b]];
    assert!((x.config() == y.config()) == (a == b));
    assert!((x.frame() == y.frame()) == (a == b));
    assert!(x.config() < id::FRAME && x.config() > id::CONFIG);
    assert!(x.frame() - id::FRAME == x.reply() - id::MSG_FRAME);
}

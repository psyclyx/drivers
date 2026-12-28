//! Correlation and translation properties.
use crate::{
    Ticket,
    protocol::{Disposition, classify},
};
use audioreach::{Reply, apm};
use gpr::{Header, Packet, service};
#[kani::proof]
fn basic_result_requires_token_ports_and_operation() {
    let request = Header::adsp(service::CORE, 1, kani::any(), apm::APM_CMD_GRAPH_START);
    let ticket = Ticket {
        generation: 1,
        header: request,
        reply: Reply::Basic,
    };
    let mut header = request.response(gpr::BASIC_RSP_RESULT);
    header.token = kani::any();
    header.source.port = kani::any();
    header.destination.port = kani::any();
    let bytes: [u8; 8] = kani::any();
    let packet = Packet {
        header,
        version: 0,
        extension: &[],
        payload: &bytes,
    };
    let accepted = matches!(classify(&packet, Some(ticket)), Ok(Disposition::Complete));
    let matched = header.token == request.token
        && header.source.port == 1
        && header.destination.port == service::CORE
        && bytes[..4] == request.opcode.to_le_bytes()
        && bytes[4..] == [0; 4];
    assert_eq!(accepted, matched);
}
#[kani::proof]
fn a_forgotten_answer_never_completes_the_next_request() {
    let mut first = Header::adsp(service::PRM, 2, kani::any(), 0x0100_100f);
    let next = Ticket {
        generation: 1,
        header: Header {
            token: kani::any(),
            ..first
        },
        reply: Reply::Specific(0x0200_1002),
    };
    kani::assume(first.token != next.header.token);
    first = first.response(0x0200_1002);
    let packet = Packet {
        header: first,
        version: 0,
        extension: &[],
        payload: &kani::any::<[u8; 8]>(),
    };
    assert_eq!(classify(&packet, Some(next)), Ok(Disposition::Skip));
}
#[kani::proof]
#[kani::unwind(46)]
fn relay_changes_only_the_address() {
    let mut b: [u8; 44] = kani::any();
    kani::assume(b[0] >> 4 == 6);
    let before = b;
    let new: u64 = kani::any();
    let done = crate::relay::translate(&mut b, |_, _| Some(new));
    let i: usize = kani::any();
    kani::assume(i < b.len());
    if done == Ok(true) && (32..40).contains(&i) {
        assert_eq!(b[i], new.to_le_bytes()[i - 32]);
    } else {
        assert_eq!(b[i], before[i]);
    }
}

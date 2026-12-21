//! Media command and result validation.
use crate::{
    Request,
    wire::{REPLY, RESPONSE},
};
#[kani::proof]
#[kani::unwind(13)]
fn protection() {
    let id: u32 = kani::any();
    let enabled: bool = kani::any();
    let command = Request::Protection { id, enabled };
    let b = command.encode();
    assert_eq!(Request::read(&b), Some(command));
    assert_eq!(b[8], u8::from(enabled));
    assert_eq!(b[0], 0);
}
#[kani::proof]
#[kani::unwind(13)]
fn histogram() {
    let dqe: u8 = kani::any();
    let channel: u8 = kani::any();
    let command = Request::Histogram { dqe, channel };
    let b = command.encode();
    assert_eq!(Request::read(&b), Some(command));
    assert_eq!(b[4], channel);
    assert_eq!(b[5], dqe);
    assert_eq!(b[11], 0);
}
#[kani::proof]
#[kani::unwind(5)]
fn response() {
    let mut data = [0; RESPONSE];
    let op: u32 = kani::any();
    let ret: u32 = kani::any();
    data[..4].copy_from_slice(&op.to_le_bytes());
    data[4..8].copy_from_slice(&ret.to_le_bytes());
    let cmd = Request::Protection {
        id: 0,
        enabled: true,
    };
    assert_eq!(cmd.check(&data).is_ok(), op == REPLY && ret == 0);
}

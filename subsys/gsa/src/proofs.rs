//! Symbolic wire bounds and per-target state interpretation.
use super::*;

#[kani::proof]
fn allowed_commands() {
    let image = kani::any();
    let cmd: Command = kani::any();
    let aoc = image == Image::Aoc;
    let id = cmd as u32;
    let accepted = if aoc { !matches!(id, 2 | 3) } else { id <= 4 };
    assert_eq!(cmd.valid(image), accepted);
    if let Ok(m) = Request::State(cmd).encode(image) {
        assert!(accepted);
        assert_eq!(m.bytes(), &[1, 0, 0, 0, id as u8, 0, 0, 0]);
    } else {
        assert!(!accepted);
    }
}

#[kani::proof]
fn state_numbers() {
    let image = kani::any();
    let raw = kani::any();
    let state = Status::decode(image, raw);
    let last = match image {
        Image::Aoc => 2,
        Image::Dsp => 4,
        Image::Tpu => 3,
    };
    assert_eq!(state.is_some(), raw <= last);
    assert_eq!(
        state == Some(Status::Loading),
        image == Image::Dsp && raw == 1
    );
    assert_eq!(state == Some(Status::Inactive), raw == 0);
    assert_eq!(
        state == Some(Status::Running),
        raw == 2 + u32::from(image == Image::Dsp)
    );
}

#[kani::proof]
fn unload_requires_exact_ack() {
    let n: usize = kani::any();
    kani::assume(n <= 13);
    let packet: [u8; 13] = kani::any();
    let ok = Request::Unload.decode(kani::any(), &packet[..n]) == Ok(Reply::Unloaded);
    assert_eq!(ok, n == 8 && packet[..8] == [2, 0, 0, 128, 0, 0, 0, 0]);
}

#[kani::proof]
fn start_requires_matched_success() {
    let n: usize = kani::any();
    kani::assume(n <= 13);
    let packet: [u8; 13] = kani::any();
    let image = kani::any();
    if let Ok(reply) = Request::State(Command::Start).decode(image, &packet[..n]) {
        assert_eq!(n, 12);
        assert_eq!(packet[..8], [1, 0, 0, 128, 0, 0, 0, 0]);
        let state = u32::from_le_bytes([packet[8], packet[9], packet[10], packet[11]]);
        assert_eq!(Some(reply), Status::decode(image, state).map(Reply::State));
    }
}

#[kani::proof]
fn remote_error_is_preserved() {
    let status: u32 = kani::any();
    kani::assume(status != 0);
    let mut bytes = [0u8; 8];
    bytes[0] = 1;
    bytes[3] = 128;
    bytes[4..].copy_from_slice(&status.to_le_bytes());
    assert_eq!(
        Request::State(Command::Get).decode(kani::any(), &bytes),
        Err(Error::Device(Fault::Status(status)))
    );
}

#[kani::proof]
fn storage_slots_and_lengths() {
    let slot = kani::any();
    assert_eq!(
        kdn::Slot::new(slot).map(kdn::Slot::index),
        (slot < 15).then_some(slot)
    );
    let n = usize::from(kani::any::<u8>());
    let bytes = [0; 256];
    assert_eq!(
        kdn::Wrapped::new(&bytes[..n]).is_some(),
        (1..=128).contains(&n)
    );
}

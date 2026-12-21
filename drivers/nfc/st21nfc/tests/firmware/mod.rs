//! Artificial ST boot profiles and scripted loader responses. Transition
//! APDUs contain four-byte synthetic headers only, with no credentials.
use gpio::Line;
use nci::{Tag, op};
use st21nfc::firmware::{APDU, Boot, Chip, Image, PROPERTY, Patch, Transitions};
use st21nfc_model::{Script, St21, pins::Pin};

pub(super) const RESET: Line<Pin> = Line {
    pin: Pin::Reset,
    active_low: true,
};
pub(super) const VERSION: u32 = 0x0302_0111;
pub(super) const AUTH: &[u8] = &[0, 1, 0, 0];
pub(super) const PREPARE: [&[u8]; 3] = [&[0, 2, 0, 0], &[0, 3, 0, 0], &[0, 4, 0, 0]];
pub(super) const FINAL: &[u8] = &[0, 5, 0, 0];
pub(super) const ACTIVATE: &[u8] = &[0, 6, 0, 0];
pub(super) const OK: &[u8] = &[0x90, 0];
pub(super) const RAW: &[u8] = &[
    3, 2, 1, 0x11, 0x2f, 4, 4, 0, 0x35, 0, 1, 0x2f, 4, 4, 0, 0x35, 0, 2,
];
pub(super) fn v3() -> Patch<'static> {
    Patch::new(
        Image::parse(Chip::ST54L, RAW).unwrap(),
        Transitions::V3 {
            authorize: AUTH,
            prepare: PREPARE,
            configure: FINAL,
            activate: ACTIVATE,
        },
    )
    .unwrap()
}
pub(super) fn router(chip: Chip, version: u32, customer: u16, uwb: u16) -> [u8; 30] {
    let mut raw = [0; 30];
    raw[..6].copy_from_slice(&[1, 0, 0x20, 2, 25, chip.0]);
    raw[7..11].copy_from_slice(&version.to_be_bytes());
    raw[11..14].copy_from_slice(&[1, 3, 5]);
    raw[26..28].copy_from_slice(&uwb.to_be_bytes());
    raw[28..30].copy_from_slice(&customer.to_be_bytes());
    raw
}
pub(super) fn loader() -> [u8; 65] {
    let mut data = [0; 65];
    data[0] = 0xa2;
    data
}
pub(super) fn boot(target: &mut St21, payload: &[u8]) {
    target.queue(Tag::Notification(op::RESET), payload);
}
pub(super) fn authorize(target: &mut St21) {
    target.script(Script::expect(APDU, AUTH).reply(OK));
    for bytes in PREPARE {
        target.script(Script::expect(APDU, bytes).reply(OK));
    }
}
pub(super) fn transfer(target: &mut St21, after: &[u8]) {
    target.script(Script::expect(APDU, &[0, 0x35, 0, 1]).reply(OK));
    target.script(Script::expect(APDU, &[0, 0x35, 0, 2]).reply(OK));
    target.script(Script::expect(APDU, FINAL).reply(OK));
    target.script(
        Script::expect(APDU, ACTIVATE)
            .reply(OK)
            .notify(op::RESET, after),
    );
}
pub(super) fn awake(target: &mut St21) {
    let init = [0, 1, 0, 0, 0, 4, 0, 4, 255, 0, 0, 0, 0, 2, 1, 0, 2, 0];
    target.script(
        Script::expect(op::RESET, &[0])
            .reply(&[0])
            .notify(op::RESET, &[2, 0, 0x20, 2, 0]),
    );
    target.script(Script::expect(op::INIT, &[0, 0]).reply(&init));
    target.script(
        Script::expect(PROPERTY, &[2, 1])
            .reply(&[0])
            .notify(op::RESET, &[0xa0, 0, 0x20, 2, 0]),
    );
    target.script(Script::expect(op::INIT, &[0, 0]).reply(&init));
}
pub(super) fn normal_install(target: &mut St21) {
    boot(target, &router(Chip::ST54L, 1, 2, 3));
    awake(target);
    target.script(
        Script::expect(PROPERTY, &[6, 0, 1, 2, 3])
            .reply(&[0])
            .notify(op::RESET, &loader()),
    );
    authorize(target);
    let after = router(Chip::ST54L, VERSION, 2, 3);
    assert!(matches!(Boot::parse(&after), Some(Boot::Router(_))));
    transfer(target, &after);
}

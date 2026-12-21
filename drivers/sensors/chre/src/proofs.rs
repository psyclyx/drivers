//! Correlation, delivery, header parsing and fragment progress.
use crate::{
    Code, Envelope, Key, Message, Receipt, Tag,
    delivery::{Incoming, Lookup, lookup},
    image::{HEADER, Header, Image, Loader, MAGIC},
    wire::{Delivery, LoadResult, Nanoapp},
};
use hw::{ByteSource, Instant, time::ms};

#[kani::proof]
fn union_discriminants() {
    let tag: u8 = kani::any();
    if let Some(value) = Tag::from_wire(tag) {
        assert_eq!(value as u8, tag);
        assert!((1..=47).contains(&tag));
    } else {
        assert!(tag == 0 || tag > 47);
    }
}
#[kani::proof]
fn load_reply_identity() {
    let destination: u16 = kani::any();
    let client: u16 = kani::any();
    let expected = Key::Load(71, 4);
    let reply = LoadResult {
        transaction: kani::any(),
        fragment: kani::any(),
        success: kani::any(),
    };
    let msg = Envelope {
        client,
        message: Message::Loaded(reply),
    };
    assert_eq!(
        expected.matches(destination, msg),
        client == destination && reply.transaction == 71 && reply.fragment == 4
    );
}
#[kani::proof]
fn reliable_status_routing() {
    let client: u16 = kani::any();
    let sequence: u32 = kani::any();
    let status = Delivery {
        sequence,
        code: Code(kani::any()),
    };
    let packet = Envelope {
        client,
        message: Message::Delivery(status),
    };
    assert_eq!(
        Key::Delivery(5).matches(77, packet),
        (client == 0 || client == 77) && sequence == 5
    );
    assert!(!Key::Session(0, 5).matches(77, packet));
}
#[kani::proof]
fn permissions_cover_each_requested_bit() {
    let declared: u32 = kani::any();
    let requested: u32 = kani::any();
    let msg = Nanoapp {
        permissions: declared,
        message_permissions: requested,
        ..Nanoapp::new(0, 0, 0, &[])
    };
    assert_eq!(msg.declared(), requested & declared == requested);
}
#[kani::proof]
fn binary_header() {
    let packet: [u8; HEADER] = kani::any();
    let result = Header::parse(&packet);
    assert_eq!(
        result.is_ok(),
        packet.u32_at(0) == 1 && packet.u32_at(4) == MAGIC
    );
    if let Ok(h) = result {
        assert_eq!(h.app, packet.u64_at(8));
        assert_eq!(h.target_api >> 24, u32::from(packet[32]));
        assert_eq!((h.target_api >> 16) & 255, u32::from(packet[33]));
    }
}
#[kani::proof]
fn fragment_acknowledgement() {
    let image = Image {
        header: Header {
            app: 1,
            version: 2,
            flags: 4,
            hardware: 0,
            target_api: 3,
        },
        bytes: &[0; 18],
    };
    let n: usize = kani::any();
    kani::assume(n > 0);
    let mut loader = Loader::new(image, 4, n, false).unwrap();
    let response = LoadResult {
        transaction: kani::any(),
        fragment: kani::any(),
        success: kani::any(),
    };
    let accepted = loader.accept(response).is_ok();
    assert_eq!(
        accepted,
        response.transaction == 4 && response.fragment == 1 && response.success
    );
    assert_eq!(loader.offset(), if accepted { n.min(18) } else { 0 });
    assert_eq!(loader.complete(), accepted && n >= 18);
}
#[kani::proof]
#[kani::unwind(2)]
fn duplicate_cache_retains_only_terminal_statuses() {
    let mut record = [Receipt::EMPTY];
    let packet = Envelope {
        client: 0,
        message: Message::Nanoapp(Nanoapp {
            reliable: true,
            sequence: kani::any(),
            ..Nanoapp::new(1, 3, 0, &[])
        }),
    };
    let key = Incoming::read(packet).unwrap();
    let status = Code(kani::any());
    let Lookup::New(slot) = lookup(&mut record, key, Instant::ZERO, ms(1)) else {
        panic!()
    };
    slot.save(key, Instant::ZERO, status);
    let stamp = Instant::from_nanos(kani::any());
    let retained = matches!(lookup(&mut record,key,stamp,ms(1)),Lookup::Seen(code) if code==status);
    assert_eq!(
        retained,
        status != Code::TRANSIENT && stamp.as_nanos() < 1_000_000
    );
}

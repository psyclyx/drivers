//! Checked frame and interrupt boundaries.
use crate::{Alignment, Control, Header, Interrupt, Layout, Plan, Sequence};

#[kani::proof]
fn interrupts() {
    let word: u16 = kani::any();
    if let Ok(i) = Interrupt::decode(word) {
        assert!(word & 0x80 != 0);
        assert_eq!(i.encode(), word & 0xff);
    }
}
#[kani::proof]
fn sit_boundaries() {
    let len: u32 = kani::any();
    let plan = Plan::ipc(Layout::SIT, 1, Sequence::default(), len as usize);
    if let Ok(p) = plan {
        assert!(len > 0 && len <= 2036 * 256);
        assert!(p.count() >= 1 && p.count() <= 256);
        let index: u16 = kani::any();
        if let Ok(h) = p.header(index) {
            assert!(index < p.count());
            let start = p.offset(index).unwrap();
            assert!(h.wire_len() <= 2048 && h.payload_len() > 0);
            assert!(start + h.payload_len() <= len as usize);
            assert_eq!(h.control().more(), index + 1 < p.count());
            assert_eq!(h.control().remaining(), Some((p.count() - 1 - index) as u8));
        }
    } else {
        assert!(len == 0 || len > 2036 * 256);
    }
}
#[kani::proof]
#[kani::unwind(14)]
fn sit_header() {
    let control = Control::Sit {
        config: kani::any(),
        sequence: kani::any(),
        local: kani::any(),
    };
    let length: u16 = kani::any();
    if let Ok(h) = Header::new(kani::any(), control, Alignment::Dword, usize::from(length)) {
        let mut dst = [0xaa; 12];
        assert_eq!(h.write(&mut dst), Ok(12));
        assert_eq!(Header::parse(Layout::SIT, &dst), Ok(h));
        assert_eq!(h.wire_len() & 7, 0);
        assert!(h.padding() < 8);
        assert!(!control.more() || control.remaining().unwrap() > 0);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn sipc5_sizes() {
    let bytes: [u8; 6] = kani::any();
    if let Ok(h) = Header::parse(Layout::SIPC5, &bytes) {
        assert!(h.size() >= 4 && h.size() <= 6);
        assert!(h.frame_len() >= h.size());
        assert!(h.wire_len() >= h.frame_len() && h.padding() <= 7);
        let mut dst = [0; 6];
        assert_eq!(h.write(&mut dst), Ok(h.size()));
        assert_eq!(Header::parse(Layout::SIPC5, &dst), Ok(h));
    }
}

#[kani::proof]
fn queue_addresses() {
    use crate::pktproc::Address;
    let address: u64 = kani::any();
    for mode in [Address::Bits32, Address::Bits36] {
        if let Ok(raw) = mode.encode(address) {
            assert_eq!(mode.decode(raw), address);
        }
    }
}
#[kani::proof]
#[kani::unwind(33)]
fn uplink_lengths() {
    use crate::pktproc::{CP_PADDING, Tx};
    let pad: bool = kani::any();
    let bytes: usize = kani::any();
    let addr: u64 = kani::any();
    let channel: u8 = kani::any();
    if let Ok(d) = Tx::single(addr, channel, bytes, pad) {
        let wire = d.encode().unwrap();
        assert!(addr < (1u64 << 36) && bytes > 0);
        assert_eq!(
            d.length as usize,
            bytes + if pad { CP_PADDING as usize } else { 0 }
        );
        assert_eq!(Tx::parse(&wire), Ok(d));
    }
}

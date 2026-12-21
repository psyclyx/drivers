//! Command address and reply invariants.
use crate::wire;
#[kani::proof]
fn pair() {
    let addr: u64 = kani::any();
    let [lo, hi] = wire::address(addr);
    assert_eq!(u64::from(lo) | (u64::from(hi) << 32), addr);
}
#[kani::proof]
fn count() {
    let words: [u32; 16] = kani::any();
    if let Ok(args) = wire::reply(wire::NOS, &words) {
        assert!(args.len() <= 13);
        assert_eq!(args.len(), words[2] as usize);
        assert_eq!(words[0], wire::NOS | wire::RESPONSE);
        assert_eq!(words[1], 0);
    }
}

#[kani::proof]
fn storage_dma_span() {
    let addr = kani::any::<u64>();
    let n = kani::any::<usize>();
    let slot = gsa::kdn::Slot::new(kani::any());
    let args = wire::kdn_data(addr, n, slot);
    let cap = if slot.is_some() { n } else { n.max(32) };
    let valid_len = n <= 128 && (n != 0 || slot.is_some());
    let valid_addr = addr < 1 << 36 && (cap as u64) <= (1 << 36) - addr;
    assert_eq!(args.is_ok(), valid_len && valid_addr);
    if let Ok([lo, hi, size, len, option]) = args {
        assert_eq!(addr, u64::from(lo) | (u64::from(hi) << 32));
        assert_eq!(size as usize, cap);
        assert_eq!(len as usize, n);
        assert!(option < 15);
    }
}
#[kani::proof]
fn storage_reply_length() {
    let data = [kani::any(), kani::any()];
    let n = usize::from(kani::any::<u8>() % 3);
    let words = &data[..n];
    assert_eq!(
        wire::shape(wire::KDN_DERIVE, words),
        n == 1 && data[0] == 32
    );
    assert_eq!(
        wire::shape(wire::KDN_PROGRAM, words),
        n == 1 && data[0] == 0
    );
    assert_eq!(wire::shape(wire::SJTAG_STATUS, words), n == 3);
    assert_eq!(wire::shape(wire::KDN_MODE, words), n == 0);
    assert_eq!(wire::shape(wire::KDN_RESTORE, words), n == 0);
}

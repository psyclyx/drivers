//! BAM and CCM geometry.
use crate::wire;
#[kani::proof]
fn config() {
    let pair: u8 = kani::any();
    if let Some([rx, tx]) = wire::pipes(pair) {
        assert!(rx < tx && tx <= 31);
        let be = wire::config(pair, false).unwrap();
        let le = wire::config(pair, true).unwrap();
        assert_eq!(be ^ le, 1 << 9);
        assert_eq!(le >> 5 & 15, u32::from(pair));
    } else {
        assert!(wire::config(pair, false).is_none());
    }
}
#[kani::proof]
fn ccm_workspace() {
    let n: usize = kani::any();
    if let Some(bytes) = wire::workspace(n) {
        assert_eq!(bytes % 64, 0);
        assert!(bytes >= wire::WORKSPACE && bytes <= wire::WORKSPACE + 2 * 65536);
        let formatted = wire::associated(n).unwrap();
        let (_, used) = wire::prefix(n as u16);
        assert!(formatted % 16 == 0 && usize::from(formatted) >= n + used);
        assert!(usize::from(formatted) < n + used + 16);
    }
}

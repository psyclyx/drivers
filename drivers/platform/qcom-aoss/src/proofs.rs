use crate::ctrl::block;
/// Every word written lies in the message area, and the area in RAM,
/// behind the descriptor.
#[kani::proof]
fn message_area() {
    let (offset, size): (u32, u32) = (kani::any(), kani::any());
    let ram: usize = kani::any();
    kani::assume(ram <= 0x1_0000);
    if let Some(n) = block(offset, size, ram) {
        let start = offset as usize;
        assert!(start >= 0x3c && start % 4 == 0);
        assert!((4..=100).contains(&n) && n % 4 == 0);
        assert!(4 + n <= size as usize);
        assert!(start + 4 + n <= ram);
    }
}

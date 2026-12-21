//! Line-rate arithmetic and partial byte counts.
use super::*;

#[kani::proof]
fn exact_rates() {
    let baud: u32 = kani::any();
    let line = Line::new(baud, Flow::Ready);
    let other: u32 = kani::any();
    assert_eq!(line.accepts(other, 0), baud != 0 && baud == other);
    assert_eq!(line.accepts(baud, kani::any()), baud != 0);
}

struct Port(usize);
impl Uart for Port {
    type Error = Kind;
    async fn set_line<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        _: Line,
    ) -> core::result::Result<(), Kind> {
        Ok(())
    }
    fn write(&mut self, _: &[u8]) -> core::result::Result<usize, Kind> {
        Ok(self.0)
    }
    fn read(&mut self, _: &mut [u8]) -> core::result::Result<usize, Kind> {
        Ok(self.0)
    }
    fn tx_idle(&mut self) -> core::result::Result<bool, Kind> {
        Ok(true)
    }
}

#[kani::proof]
fn partial_progress_is_checked() {
    let mut data = [0; 8];
    let mut t = Transfer::read(&mut data);
    let count: usize = kani::any();
    let r = t.poll(&mut Port(count));
    assert_eq!(r.is_ok(), count <= 8);
    assert_eq!(t.remaining() + t.transferred(), 8);
    assert_eq!(t.transferred(), if count <= 8 { count } else { 0 });
    let next: usize = kani::any();
    let before = t.remaining();
    let r = t.poll(&mut Port(next));
    assert_eq!(r.is_ok(), before == 0 || next <= before);
    assert!(t.remaining() <= before);
}

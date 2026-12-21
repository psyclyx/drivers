//! Fallible claim transports can fail after a write takes effect.
use coresight::{Claim, ClaimPort, Error, Fault, Invalid, Result};
#[derive(Default)]
struct Bank {
    bits: u32,
    fail: bool,
    writes: usize,
}
impl ClaimPort for Bank {
    fn tags(&mut self) -> Result<u32> {
        Ok(self.bits)
    }
    fn change(&mut self, set: bool) -> Result<()> {
        self.writes += 1;
        if set {
            self.bits |= 2;
        } else {
            self.bits &= !2;
        }
        if core::mem::take(&mut self.fail) {
            return Err(Error::Gone);
        }
        Ok(())
    }
}
#[test]
fn interrupted_claim() {
    let mut b = Bank {
        fail: true,
        ..Bank::default()
    };
    let mut owner = Claim::new();
    assert_eq!(owner.acquire(&mut b), Err(Error::Gone));
    assert!(owner.held());
    assert_eq!(owner.verify(b.bits), Err(Invalid::Unclaimed.into()));
    b.bits |= 1;
    assert_eq!(owner.release(&mut b), Err(Fault::Lost(3).into()));
    assert_eq!(b.bits, 3);
    b.bits = 2;
    owner.release(&mut b).unwrap();
    assert_eq!(b.bits, 0);
    assert!(!owner.held());
}
#[test]
fn interrupted_release() {
    let mut b = Bank::default();
    let mut owner = Claim::new();
    owner.acquire(&mut b).unwrap();
    owner.verify(b.bits).unwrap();
    b.fail = true;
    assert_eq!(owner.release(&mut b), Err(Error::Gone));
    assert!(owner.held());
    b.bits = 1;
    owner.release(&mut b).unwrap();
    assert_eq!(b.bits, 1);
    assert_eq!(b.writes, 2);
    assert!(!owner.held());
}

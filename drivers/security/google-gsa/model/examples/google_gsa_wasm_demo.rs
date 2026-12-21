//! KDN lifecycle, TPM datagram and application call.
use google_gsa::{Config, Controller, Datagram};
use google_gsa_model::Gsa;
use gsa::kdn::{Operation, Service, Slot, Update, Wrapped};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Gsa::default(), DMA_BASE);
    let mut c = Controller::new(s.mmio(), s.alloc(4096, 4096), Config::LINUX).unwrap();
    c.start(&s).unwrap();
    s.run(c.kdn(&s, Operation::Configure)).unwrap();
    s.run(c.acquire(&s)).unwrap();
    let slot = Slot::new(2).unwrap();
    let key = Wrapped::new(&[0xaa; 88]).unwrap();
    s.run(c.kdn(&s, Operation::Update(Update::Program(slot, key))))
        .unwrap();
    s.with_device(|d, _| d.keys.host_reset());
    s.run(c.kdn(&s, Operation::Restore)).unwrap();
    s.with_device(|d, _| assert_eq!(d.keys.live, 4));
    s.run(c.kdn(&s, Operation::Update(Update::Evict(slot))))
        .unwrap();
    s.with_device(|d, _| assert_eq!(d.keys.retained, 0));
    s.run(c.datagram(&s, 4, Datagram::Write(&[1, 2, 3])))
        .unwrap();
    s.with_device(|d, _| {
        assert_eq!(d.datagram, [1, 2, 3]);
        d.reply = vec![5, 6];
    });
    let mut out = [0; 4];
    let r = s.run(c.call(&s, 1, 0, &[0], &mut out)).unwrap();
    assert_eq!(out, [5, 6, 0, 0]);
    println!("google-gsa {} bytes", r.length);
    s.run(c.release(&s)).unwrap();
    c.stop(&s).unwrap();
}

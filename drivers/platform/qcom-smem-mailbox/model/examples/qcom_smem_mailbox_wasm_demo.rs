//! Send one record to the modem and take its answer.
use hw::time::ms;
use qcom_smem::{Config, Controller as Smem};
use qcom_smem_mailbox::Mailbox;
use qcom_smem_mailbox_model::{Client, Model, Peer, firmware};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut mem = Smem::new(s.mmio(), s.alloc(16384, 4096), Config::APPS).unwrap();
    let modem = s.with_bus(|b| {
        let parts = firmware::partitioned(b.region_mut(DMA_BASE), &[1], 1024);
        let client = Client {
            id: 0,
            read: 64,
            write: 64,
        };
        Peer::boot(b, DMA_BASE, parts[1], &[client])
    });
    s.run_within(ms(100), mem.start(&s)).unwrap().unwrap();
    let mut m = s
        .run_within(ms(100), Mailbox::attach(&s, &mut mem))
        .unwrap()
        .unwrap()
        .unwrap();
    m.open(0).unwrap();
    let mem = mem.memory().unwrap();
    m.write(&s, mem, 0, 1234, b"channel 6").unwrap().unwrap();
    s.with_bus(|b| {
        assert_eq!(modem.take(b, 0).unwrap().data, 1234_u64.to_le_bytes());
        assert_eq!(modem.take(b, 0).unwrap().data, b"channel 6");
        modem.send(b, 0, None, 1, b"ok");
    });
    let mut answer = [0; 8];
    let got = m.read(&s, mem, 0, &mut answer).unwrap().unwrap();
    assert_eq!(&answer[..got.length], b"ok");
    m.close(&s, mem, 0).unwrap();
    println!("Mailbox records passed in both directions");
}

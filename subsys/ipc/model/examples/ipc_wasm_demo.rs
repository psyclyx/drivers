//! Packet loopback under backpressure.
use hw::{Bound, time::ms};
use ipc::{Packet, recv};
use ipc_model::Queue;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut port = Queue::new(1, 64);
    assert!(port.try_send(b"rpc").unwrap());
    assert!(!port.try_send(b"busy").unwrap());
    port.incoming.append(&mut port.outgoing);
    let mut b = [0; 3];
    assert_eq!(
        s.run(recv(&mut port, &s, &mut b, Bound::new(ms(1), ms(1)))),
        Ok(3)
    );
    assert_eq!(&b, b"rpc");
    println!("ipc loopback ok");
}

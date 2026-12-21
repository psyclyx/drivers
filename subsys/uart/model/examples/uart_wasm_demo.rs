//! Drain two partial FIFO bursts and read them back.
use hw::{
    Bound,
    time::{ms, us},
};
use sim::{DMA_BASE, FlatRegs, Sim};
use uart::{Flow, Line, Transfer, Uart, drain};
use uart_model::Model;
fn main() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Model::default();
    let line = Line::new(3_000_000, Flow::RtsCts);
    let bound = Bound::new(ms(2), us(10));
    let bytes = b"partial serial transfer";
    let mut reply = [0; 23];
    s.run(p.set_line(&s, line)).unwrap();
    s.run(Transfer::write(bytes).finish(&mut p, &s, bound))
        .unwrap();
    s.run(drain(&mut p, &s, bound)).unwrap();
    s.run(Transfer::read(&mut reply).finish(&mut p, &s, bound))
        .unwrap();
    assert_eq!(&reply, bytes);
    println!("{} bytes at {} baud", reply.len(), line.baud);
}

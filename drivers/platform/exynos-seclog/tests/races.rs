//! Append at the two sides of the consumer's publication check.
use exynos_seclog::{
    Config, Controller, Fault,
    wire::{BYTES, HEADER, INFO, READ, WRITE},
};
use exynos_seclog_model::{Conduit, Model};
use hw::{BusAddr, DmaBuffer};
use sim::{DMA_BASE, Sim, SimDma};

struct Racing<'a> {
    sim: &'a Sim<Model>,
    buf: SimDma<Model>,
    before_check: bool,
}
impl Racing<'_> {
    fn append_once(&self) {
        self.sim.with_device(|d, cx| {
            if cx.read_u32_le(DMA_BASE.offset(WRITE as u64)) == 1 {
                assert!(d.append(cx, 0, 9, 3, b"second"));
            }
        });
    }
}
impl DmaBuffer for Racing<'_> {
    fn bus_addr(&self) -> BusAddr {
        self.buf.bus_addr()
    }
    fn len(&self) -> usize {
        self.buf.len()
    }
    fn read_bytes(&self, i: usize, dst: &mut [u8]) {
        self.buf.read_bytes(i, dst);
        if self.before_check && i == INFO + HEADER {
            self.append_once();
        }
    }
    fn write_bytes(&mut self, i: usize, src: &[u8]) {
        if !self.before_check && i == READ {
            self.append_once();
        }
        self.buf.write_bytes(i, src);
    }
    fn sync_for_cpu(&self, i: usize, n: usize) {
        self.buf.sync_for_cpu(i, n);
    }
    fn sync_for_device(&self, i: usize, n: usize) {
        self.buf.sync_for_device(i, n);
    }
}
fn run(before_check: bool) {
    let s = Sim::new(Model::default(), DMA_BASE);
    let buf = Racing {
        sim: &s,
        buf: s.alloc(BYTES, 4096),
        before_check,
    };
    let mut c = Controller::new(buf, Config { hwirq: 33 })
        .map_err(|e| e.0)
        .unwrap();
    c.register(&s, &mut Conduit::new(&s, s.mmio())).unwrap();
    s.with_device(|d, cx| assert!(d.append(cx, 0, 9, 2, b"first")));
    let mut out = [0; 10];
    if before_check {
        assert_eq!(c.pop(&s, 0, &mut out), Err(Fault::Changed.into()));
        s.with_device(|_, cx| assert_eq!(cx.read_u32_le(DMA_BASE.offset(READ as u64)), 0));
    }
    for message in [&b"first"[..], b"second"] {
        let n = c.pop(&s, 0, &mut out).unwrap().unwrap().len;
        assert_eq!(&out[..n], message);
    }
    assert_eq!(c.pop(&s, 0, &mut out), Ok(None));
}
#[test]
fn retry_on_publication_during_copy() {
    run(true);
}
#[test]
fn keep_cursor_for_append_during_ack() {
    run(false);
}

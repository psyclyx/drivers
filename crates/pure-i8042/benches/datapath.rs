//! Data-path cost against a `Hal` with no device behind it: the two
//! registers are an array, the clock and logs are no-ops. What remains is
//! the driver's own work: one `poll` (a status load, a data load, the byte
//! classification), one keyboard byte through the PS/2 filter and the
//! set-2 decoder, one mouse byte completing a packet.

#![allow(missing_docs)]

use core::hint::black_box;
use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use pure_hw::ArrayMmio;
use pure_i8042::atkbd::Keyboard;
use pure_i8042::ctrl::{Config, Controller};
use pure_i8042::ps2::{RxByte, RxFlags};
use pure_i8042::psmouse::{Mouse, MouseState};
use pure_i8042::wire::MouseProtocol;

/// Data at 0, status at 4: two dwords.
type Regs = ArrayMmio<2>;

/// What a reader inspects with `cargo asm`: one status load, one data
/// load when `OBF`, the classification.
#[inline(never)]
pub fn probe_poll(ctrl: &mut Controller<Regs>) -> Option<pure_i8042::Byte> {
    ctrl.poll()
}

fn bench(c: &mut Criterion) {
    let mut g = c.benchmark_group("datapath");
    g.throughput(Throughput::Elements(1));

    g.bench_function("poll_empty", |b| {
        let mut ctrl = Controller::new(Regs::new(), Config::LINUX);
        ctrl.mmio().set_word(4, 0x1c);
        b.iter(|| black_box(probe_poll(&mut ctrl)));
    });

    g.bench_function("poll_kbd_byte", |b| {
        let mut ctrl = Controller::new(Regs::new(), Config::LINUX);
        ctrl.mmio().set_word(4, 0x1d);
        ctrl.mmio().set_word(0, 0x1c);
        b.iter(|| black_box(probe_poll(&mut ctrl)));
    });

    g.bench_function("kbd_receive_byte_translated", |b| {
        let mut kbd = Keyboard::new(true);
        kbd.dec.enable();
        let mut i = 0u8;
        b.iter(|| {
            // make / break of 'A' in set 1.
            i ^= 0x80;
            black_box(kbd.receive_byte(RxByte {
                data: 0x1e | i,
                flags: RxFlags::NONE,
            }))
        });
    });

    g.bench_function("mouse_receive_packet_4", |b| {
        let mut mouse = Mouse::new();
        mouse.dec.protocol = MouseProtocol::IntelliMouse;
        mouse.set_state(MouseState::Activated);
        let pkt = [0x09u8, 0x02, 0xfe, 0xff];
        b.iter(|| {
            let mut last = None;
            for &d in &pkt {
                last = Some(mouse.receive_byte(RxByte {
                    data: d,
                    flags: RxFlags::NONE,
                }));
            }
            black_box(last)
        });
    });

    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);

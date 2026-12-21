//! Match a write within a caller-selected 8 KiB window.
use coresight::TraceId;
use exynos_bdu::{Config, Controller, Filter, Format, Selector};
use exynos_bdu_model::{DEBUG, Model, Transfer};
use sim::{DMA_BASE, Sim};
use syscon::Direct;
fn main() {
    let h = Sim::new(Model::default(), DMA_BASE);
    let mut sys = Direct::new(h.mmio(), 0x44);
    let mut c = Controller::new(
        h.mmio(),
        Config {
            selector: Selector {
                base: 0x50,
                point: 3,
                offset: DEBUG.offset,
                mux: 0x23,
            },
            filter: Filter {
                path: 0xa0,
                ignore_path: 0xf,
                rdwr: Some(true),
                format: Format::Address {
                    value: 0x8_0380_0000,
                    ignore: 0x1fff,
                },
            },
            id: TraceId::new(71).unwrap(),
        },
    )
    .unwrap();
    c.start(&h, &mut sys).unwrap();
    let event = Transfer {
        path: 0xa5,
        address: 0x8_0380_00f8,
        rdwr: true,
    };
    let sample = h.with_device(|d, _| d.offer(event)).unwrap();
    assert_eq!(sample.id, 71);
    assert!(
        h.with_device(|d, _| d.offer(Transfer {
            rdwr: false,
            ..event
        }))
        .is_none()
    );
    c.stop(&h, &mut sys).unwrap();
    println!("Filtered transfer on trace ID {}", sample.id);
}

//! Exercise a full descriptor table and the first chained page.
use coresight_tmc::{
    Config, Controller, Kind, Storage,
    wire::{PAGE, table_size},
};
use coresight_tmc_model::{Model, ModelConfig};
use hw::DmaBuffer;
use sim::{DMA_BASE, Sim};
#[test]
fn boundary() {
    for count in [1024, 1025] {
        let s = Sim::new(Model::new(ModelConfig::new(Kind::Etr)), DMA_BASE);
        let mut pages: Vec<_> = (0..count).map(|_| s.alloc(PAGE, 4096)).collect();
        let expected: Vec<_> = pages.iter().map(|p| p.bus_addr().0).collect();
        let table = s.alloc(table_size(count).unwrap(), 4096);
        let mut c = Controller::external(
            s.mmio(),
            Config::CIRCULAR,
            Storage::Scatter {
                table,
                pages: &mut pages,
            },
        )
        .unwrap();
        s.run(c.start(&s)).unwrap();
        s.with_device(|m, _| assert_eq!(m.pages(), expected));
        s.run(c.stop(&s)).unwrap();
        let Ok(Storage::Scatter { table, .. }) = c.into_buffers() else {
            panic!("missing table")
        };
        let last = table.read_u32_le(4092);
        if count == 1024 {
            assert_eq!(last & 3, 1);
            assert_eq!(u64::from(last >> 4) << 12, expected[1023]);
        } else {
            assert_eq!(last & 3, 3);
            assert_eq!(u64::from(last >> 4) << 12, table.bus_addr().0 + 4096);
            assert_eq!(table.read_u32_le(4096) & 3, 2);
            assert_eq!(table.read_u32_le(4100) & 3, 1);
        }
    }
}

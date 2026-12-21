//! Every DMA operation from identification through queue teardown
//! travels behind the same SMMU v500 stream. The SDCC has 32-bit DMA
//! and all physical pages are above 4 GiB.
#[path = "common/msm.rs"]
mod common;

use common::{S, card_model, emmc};
use hw::{BusAddr, DmaBuffer, Segment, Window, dma::Remap};
use iommu::{
    Prot,
    lease::{Lease, Mapping},
};
use sdhci::{
    Controller,
    card::{
        mmc,
        partition::{Area, Transfer},
    },
    cqhci::{Config as QueueConfig, Layout, Queue, Request, State},
    wire::Direction,
};
use sdhci_model::{CardConfig, MsmModel, msm::CQ};
use sim::{DMA_BASE, DmaFault, DmaPages, Sim};
use smmu_v2::{Config, Controller as Smmu, Domain, Policy, Stream};
use smmu_v2_model::{BYTES, FIRST, Model, dma_pages};

const PAGE: usize = 4096;
const SID: u16 = FIRST + 12;

#[test]
fn hs400_early_io_boot_read_and_queued_dma() {
    let mm = Sim::new(Model::default(), DMA_BASE);
    let mut smmu = Smmu::new(mm.mmio(), Config::v500(BYTES));
    mm.run(smmu.start(&mm)).unwrap();
    let mut domain = Domain::<_, 4>::new(mm.alloc(PAGE, 4096), smmu.domain(3).unwrap()).unwrap();
    for _ in 0..3 {
        assert!(domain.give(mm.alloc(PAGE, 4096)).is_ok());
    }
    let sid = Stream::exact(SID);
    mm.run(smmu.attach(&mm, sid, &domain, Policy::DEFAULT))
        .unwrap();

    let mut medium = CardConfig::hs400(512, true);
    medium.mmc_boot_mult = 1;
    medium.mmc_part_config = 0x50;
    medium.mmc_cmdq_depth = 32;
    let s = S::new(MsmModel::new(card_model(medium)), BusAddr(0x1_8000_0000));
    let mut cfg = emmc();
    cfg.dma32 = true;
    let queue = QueueConfig {
        per_tag: 8,
        ..QueueConfig::LINUX
    };
    let table_bytes = Layout::new(false, false, queue.per_tag)
        .bytes()
        .next_multiple_of(PAGE);
    let raw = [PAGE, PAGE, table_bytes, PAGE * 2, PAGE * 2].map(|len| s.alloc(len, 4096));
    let mappings = core::array::from_fn::<_, 5, _>(|i| Mapping {
        iova: 0x20_0000 + i as u64 * 0x1_0000,
        pa: raw[i].bus_addr().0,
        len: raw[i].len() as u64,
        prot: match i {
            1 => Prot::RW,    // EXT_CSD and switch scratch
            4 => Prot::WRITE, // read payload
            _ => Prot::READ,  // ADMA, queue and write payload
        },
    });
    let mut lease = Lease::new(&domain, &mappings).unwrap();
    mm.run(lease.activate(&mm, &mut domain, &mut smmu)).unwrap();
    let pages = dma_pages(&mm, &mut smmu, SID, lease.mappings()).unwrap();
    s.with_bus(|bus| {
        pages.install(bus);
        let hidden = raw[0].bus_addr();
        assert_eq!(
            bus.try_read(hidden, &mut [0]),
            Err(DmaFault::Rejected(hidden))
        );
        let adma = BusAddr(mappings[0].iova);
        assert_eq!(bus.try_write(adma, &[0]), Err(DmaFault::Rejected(adma)));
    });
    let [adma, mut scratch, table, mut src, dst] = raw
        .into_iter()
        .enumerate()
        .map(|(i, d)| {
            lease
                .remap(&domain, i, d)
                .unwrap_or_else(|_| panic!("unmapped buffer {i}"))
        })
        .collect::<Vec<_>>()
        .try_into()
        .unwrap_or_else(|_| panic!("allocation count"));
    let mut host = Controller::new_msm(s.mmio(), Some(adma), MsmModel::provider(&s), cfg).unwrap();
    s.run(host.add_host(&s)).unwrap();
    let card = s.run(mmc::attach(&mut host, &s, &mut scratch)).unwrap();
    assert!(card.enhanced_strobe && host.platform().calibrated());
    assert!(!host.info().dma64);
    let mut q = Queue::new(host, card, Window::new(s.mmio(), CQ), table, None, queue);
    s.run(q.start(&s)).unwrap();
    // The selected boot area's access bits are changed temporarily.
    // BOOT_PARTITION_ENABLE and BOOT_ACK stay intact.
    s.with_device(|m, _| {
        assert!(
            m.host_mut()
                .card_mut()
                .unwrap()
                .load_sector(2, 7, [0x3b; 512])
        );
    });
    let boot = Transfer {
        area: Area::Boot(1),
        direction: Direction::Read,
        lba: 7,
        blocks: 1,
        segments: &[Segment::new(dst.bus_addr(), 512)],
    };
    s.run(q.transfer_partition(&s, &boot)).unwrap();
    dst.sync_for_cpu(0, 512);
    let mut sector = [0; 512];
    dst.read_bytes(0, &mut sector);
    assert_eq!(sector, [0x3b; 512]);
    assert_eq!(q.state(), State::Running);
    s.with_device(|m, _| assert_eq!(m.host().card().unwrap().ext_csd()[179], 0x50));

    let expected: Vec<u8> = (0..src.len()).map(|i| (i ^ (i >> 7)) as u8).collect();
    src.write_bytes(0, &expected);
    src.sync_for_device(0, src.len());
    let write = [
        Segment::new(src.bus_addr(), 512),
        Segment::new(src.bus_addr().offset(512), 7680),
    ];
    q.issue(&s, &Request::new(30, 5, 16, Direction::Write, &write))
        .unwrap();
    assert_eq!(s.run(q.wait(&s)).unwrap().tags, 1 << 30);
    q.flush(&s).unwrap();
    assert_eq!(s.run(q.wait(&s)).unwrap().tags, 1 << 31);
    let read = [Segment::new(dst.bus_addr(), 8192)];
    q.issue(&s, &Request::new(0, 5, 16, Direction::Read, &read))
        .unwrap();
    assert_eq!(s.run(q.wait(&s)).unwrap().tags, 1);
    dst.sync_for_cpu(0, dst.len());
    let mut actual = vec![0; dst.len()];
    dst.read_bytes(0, &mut actual);
    assert_eq!(actual, expected);

    s.run(q.stop(&s)).unwrap();
    let mut parts = q.into_parts().unwrap_or_else(|_| panic!("queue busy"));
    s.run(parts.host.remove_host(&s)).unwrap();
    let buffers = [
        parts.host.into_buffer().unwrap(),
        scratch,
        parts.table,
        src,
        dst,
    ]
    .map(Remap::into_inner);
    for (d, m) in buffers.iter().zip(mappings) {
        assert_eq!(d.bus_addr().0, m.pa);
    }
    s.with_bus(|bus| DmaPages::new(PAGE as u32).unwrap().install(bus));
    mm.run(lease.release(&mm, &mut domain, &mut smmu)).unwrap();
    assert!(lease.is_clear());
    mm.run(smmu.detach(&mm, sid)).unwrap();
    mm.run(smmu.stop(&mm)).unwrap();
    drop(buffers);
}

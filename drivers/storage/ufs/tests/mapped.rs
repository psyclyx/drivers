//! DMA translation of the complete legacy UFS host. The synthetic
//! controller supports only 32-bit IOVAs and all physical pages sit
//! above 4 GiB. Every descriptor, command and data byte crosses the
//! same stream. The model checks the ICE metadata and uses plaintext.
mod common;

use common::{Dev, QSim, ms, qcom_cfg, wait_tag, with_ice};
use hw::{BusAddr, DmaBuffer, Segment, dma::Remap};
use iommu::{
    Prot,
    lease::{Lease, Mapping},
};
use qcom_ice::{Context, keys::Update};
use scsi::transfer::Operation;
use sim::{DMA_BASE, DmaFault, DmaPages, Sim, SimDma};
use smmu_v2::{Config, Controller, Domain, Policy, Stream};
use smmu_v2_model::{BYTES, FIRST, Model as V500, dma_pages};
use ufs::{
    Queue, TaskList, TransferList, Transport,
    service::{Data, Slot, Transfer},
    utmrl_bytes,
};
use ufs_model::{
    Boot,
    qcom::{IceRequest, ModelConfig, QcomModel},
};

const SID: u16 = FIRST + 8;
const BLOCK: usize = 4096;
const DATA: usize = 3 * BLOCK;
type Buffer = Remap<SimDma<QcomModel>>;

fn fixture() -> ModelConfig {
    let mut boot = Boot {
        selected: 2,
        ..Boot::default()
    };
    boot.ids[1] = 2;
    let mut model = ModelConfig {
        ice: Some(qcom_ice_model::ModelConfig::default()),
        ..ModelConfig::default()
    };
    model.host.s64 = false;
    model.host.nutrs = 8;
    model.host.lanes = 1;
    model.host.max_hs_gear = 3;
    model.host.lus = 2;
    model.host.lu0_blocks = 16;
    model.host.max_blocks = 2;
    model.host.features.boot = Some(boot);
    model.host.discard = None;
    model
}

fn encrypted(
    s: &QSim,
    q: &mut TransferList<sim::SimMmio<QcomModel>, Buffer>,
    disk: &ufs::service::Disk,
    buffer: &Buffer,
    op: Operation,
) {
    let plan = disk.plan(op, 3, DATA as u64, DATA as u32, false).unwrap();
    let mut offset = 0;
    for cmd in plan {
        let len = cmd.data_len as usize;
        let data = Segment::new(buffer.bus_addr().offset(offset as u64), cmd.data_len);
        let ctx = Context {
            slot: 2,
            data_unit: BLOCK as u32,
            dun: 0x1_00ab_cdef + (offset / BLOCK) as u64,
        };
        let tag = q.reserve().unwrap();
        buffer.sync_for_device(offset, len);
        q.issue_ice(s, tag, disk.unit().unit_index, &cmd, &[data], ctx)
            .unwrap();
        let done = wait_tag(s, q, tag, ms(1)).unwrap();
        assert!(done.outcome(q.config().quirks).is_good());
        assert_eq!(done.resid(), 0);
        if op == Operation::Read {
            buffer.sync_for_cpu(offset, len);
        }
        offset += len;
    }
    assert_eq!(offset, DATA);
}

#[test]
fn mapped_single_lane_boot_read_and_ice_round_trip() {
    let mm = Sim::new(V500::default(), DMA_BASE);
    let mut host = Controller::new(mm.mmio(), Config::v500(BYTES));
    mm.run(host.start(&mm)).unwrap();
    let mut domain = Domain::<_, 4>::new(mm.alloc(BLOCK, 4096), host.domain(2).unwrap()).unwrap();
    for _ in 0..3 {
        assert!(domain.give(mm.alloc(BLOCK, 4096)).is_ok());
    }
    let stream = Stream::exact(SID);
    mm.run(host.attach(&mm, stream, &domain, Policy::DEFAULT))
        .unwrap();

    let model = fixture();
    let config = qcom_cfg(&model);
    let s = Sim::new(QcomModel::new(model), BusAddr(0x2_0000_0000));
    let mut c = with_ice(&s, config).unwrap();
    let cfg = c.list_config(4).unwrap();
    assert!(!cfg.s64);
    let sizes = [
        cfg.utrl_bytes(),
        cfg.ucd_bytes(),
        Dev::BYTES,
        utmrl_bytes(c.nutmrs()),
        BLOCK,
        DATA,
        DATA,
    ];
    let raw = sizes.map(|n| s.alloc(n.next_multiple_of(BLOCK), 4096));
    let maps = core::array::from_fn::<_, 7, _>(|i| Mapping {
        iova: 0x10_0000 - i as u64 * 0x1_0000,
        pa: raw[i].bus_addr().0,
        len: raw[i].len() as u64,
        prot: match i {
            5 => Prot::READ,
            6 => Prot::WRITE,
            _ => Prot::RW,
        },
    });
    let mut lease = Lease::new(&domain, &maps).unwrap();
    mm.run(lease.activate(&mm, &mut domain, &mut host)).unwrap();
    let pages = dma_pages(&mm, &mut host, SID, lease.mappings()).unwrap();
    s.with_bus(|bus| {
        pages.install(bus);
        let address = raw[0].bus_addr();
        assert_eq!(
            bus.try_read(address, &mut [0]),
            Err(DmaFault::Rejected(address))
        );
        let src = BusAddr(maps[5].iova);
        let dst = BusAddr(maps[6].iova);
        assert_eq!(bus.try_write(src, &[0]), Err(DmaFault::Rejected(src)));
        assert_eq!(bus.try_read(dst, &mut [0]), Err(DmaFault::Rejected(dst)));
    });

    let [utrl, ucds, dev, tasks, service, mut src, dst] = raw
        .into_iter()
        .enumerate()
        .map(|(i, d)| {
            lease
                .remap(&domain, i, d)
                .unwrap_or_else(|_| panic!("missing lease {i}"))
        })
        .collect::<Vec<_>>()
        .try_into()
        .unwrap_or_else(|_| panic!("allocation count"));
    let mut q = TransferList::new(cfg, s.mmio(), utrl, ucds).unwrap();
    let mut tasks = TaskList::new(c.nutmrs(), c.quirks(), s.mmio(), tasks).unwrap();
    let mut dev = c.dev_cmd_slot(dev).unwrap();
    let mut info = s.run(c.bring_up(&s, &mut q, &mut dev, &mut tasks)).unwrap();
    assert_eq!(c.pwr_info().lane_rx, 1);

    // Read the active boot unit via normal SCSI commands on its actual LU.
    s.with_device(|m, _| m.host_mut().lu_mut(1).unwrap().fill(0xa5));
    let mut slot = Slot::new(service);
    let boot = s
        .run(
            c.maintenance(&s, &mut dev, &mut q, &info)
                .unwrap()
                .boot_luns(),
        )
        .unwrap()
        .unwrap();
    let active = boot.active().unwrap();
    let disk = s
        .run(
            c.maintenance(&s, &mut dev, &mut q, &info)
                .unwrap()
                .probe_io(&mut slot, active.unit_index),
        )
        .unwrap();
    assert_eq!(disk.unit(), active);
    let mut bytes = vec![0; 2 * BLOCK];
    s.run(slot.transfer(
        &c,
        &s,
        &mut q,
        &disk,
        Transfer {
            lba: 2,
            fua: false,
            data: Data::Read(&mut bytes),
        },
    ))
    .unwrap();
    assert!(bytes.iter().all(|&v| v == 0xa5));

    // Bind a synthetic wrapped key, exercise both data directions,
    // and evict it before stopping the host.
    let disk = s
        .run(
            c.maintenance(&s, &mut dev, &mut q, &info)
                .unwrap()
                .probe_io(&mut slot, 0),
        )
        .unwrap();
    let km = Sim::new(
        qcom_hwkm_model::Model::new(qcom_hwkm_model::ModelConfig::default()),
        DMA_BASE,
    );
    let (mut master, mut keys) = qcom_hwkm_model::attach(
        &km,
        c.platform().profile().unwrap(),
        qcom_hwkm::Config::HOLI,
    );
    km.run(keys.start(&mut master, &km)).unwrap();
    q.invalidate_ice().unwrap();
    km.run(q.update_ice(
        &km,
        &mut keys,
        Update::Install {
            slot: 2,
            data_unit: BLOCK as u32,
            key: qcom_hwkm::Wrapped::parse(&[0; 68]).unwrap(),
        },
    ))
    .unwrap();
    let data: Vec<_> = (0..DATA).map(|i| (i / 67) as u8).collect();
    src.write_bytes(0, &data);
    encrypted(&s, &mut q, &disk, &src, Operation::Write);
    // Keep the IOVA lease and installed key across retained sleep.
    let ports = ufs::pm::Ports {
        host: &mut c,
        list: &mut q,
        dev: &mut dev,
        tasks: &mut tasks,
        service: &mut slot,
        info: &mut info,
    };
    let mut pm = ufs::pm::Session::new(ports, ufs::pm::Target::SLEEP, &[0]).unwrap();
    s.run(pm.suspend(&s)).unwrap();
    s.run(pm.resume(&s)).unwrap();
    assert!(!pm.restarted());
    encrypted(&s, &mut q, &disk, &dst, Operation::Read);
    let mut back = vec![0; DATA];
    dst.read_bytes(0, &mut back);
    assert_eq!(back, data);
    let expected = |dun: u64| IceRequest {
        slot: 2,
        dun: 0x1_00ab_cdef + dun,
    };
    s.with_device(|m, _| {
        assert_eq!(
            m.encrypted(),
            [expected(0), expected(2), expected(0), expected(2)]
        );
    });
    km.run(q.update_ice(&km, &mut keys, Update::Evict(2)))
        .unwrap();
    km.run(keys.stop(&km)).unwrap();
    s.run(c.lu_reset(&s, &mut tasks, 0)).unwrap();
    s.run(c.power_off(&s)).unwrap();
    assert!(q.on_stop().is_empty());
    let (utrl, ucds) = q.into_buffers();
    let service = slot
        .into_buffer()
        .unwrap_or_else(|_| panic!("service busy"));
    let all = [
        utrl,
        ucds,
        dev.into_buffer(),
        tasks.into_buffer(),
        service,
        src,
        dst,
    ]
    .map(Remap::into_inner);
    for (original, m) in all.iter().zip(maps) {
        assert_eq!(original.bus_addr().0, m.pa);
    }

    s.with_bus(|bus| DmaPages::new(BLOCK as u32).unwrap().install(bus));
    mm.run(lease.release(&mm, &mut domain, &mut host)).unwrap();
    assert!(lease.is_clear());
    mm.run(host.detach(&mm, stream)).unwrap();
    mm.run(host.stop(&mm)).unwrap();
    drop(all);
}

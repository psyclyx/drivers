//! Shared ownership ordering and optional SPI image transfer.
mod common;
use common::*;
use cpif::Mode;
use exynos_cpif::{
    Error, Invalid, Lane,
    boot::{Image, spi_image},
};
use exynos_usi::Controller as Usi;
use exynos_usi_model::{ModelConfig, SPI_CONFIG, UsiModel};
use hw::{Fence, Kind, error::BusError, time::ms};
use probe::{DmaOp, Faulty, Record, Removal, audit};
use sim::{DMA_BASE, Sim};
use spi_model::{Fault, SimSpi};

#[test]
fn dma_sync_at_queue_publication() {
    let (s, mut c) = standard();
    c.prepare(&s, Mode::Boot, 1).unwrap();
    image(&s, &mut c, Image::Single, b"caller bytes");
    s.run(c.finish_image(&s)).unwrap();
    c.start(&s).unwrap();
    handshake(&s, &mut c);
    let start = s.records().len();
    for n in 0..3_u8 {
        assert!(c.send(&s, 94, &[n; 14]).unwrap());
        assert!(bell(&s, &mut c).message().is_some());
        assert_eq!(collect(&s, Lane::Raw, Mode::Ipc), 1);
        deliver(&s, Lane::Raw, 94, &[n; 5]);
        assert!(
            c.receive_frame(&s, Lane::Raw, &mut [0; 5])
                .unwrap()
                .is_some()
        );
    }
    let trace = s.records();
    assert_eq!(audit::fences(&trace, &[]).next(), None);
    assert_eq!(audit::sync(&trace, &[]).next(), None);
    let mut writes = 0;
    let mut reads = 0;
    let pair = config().map.raw;
    let base = pair.cursors as usize;
    for (i, event) in trace.iter().enumerate().skip(start) {
        let Record::Dma(d) = event.record else {
            continue;
        };
        if d.len != 4 {
            continue;
        }
        if d.op == DmaOp::Write && [base, base + 12].contains(&d.offset) {
            assert_eq!(trace[i - 1].record, Record::Fence(Fence::DmaWrite));
            assert!(
                matches!(trace[i+1].record,Record::Dma(sync) if sync.offset==d.offset&&sync.op==DmaOp::SyncForDevice&&sync.len==4)
            );
            assert_eq!(trace[i + 2].record, Record::Fence(Fence::Full));
            writes += 1;
        }
        if d.op == DmaOp::Read && [base + 4, base + 8].contains(&d.offset) {
            assert!(
                matches!(trace[i-1].record,Record::Dma(sync) if sync.offset==d.offset&&sync.op==DmaOp::SyncForCpu&&sync.len==4)
            );
            if d.offset == base + 8 {
                assert_eq!(trace[i + 1].record, Record::Fence(Fence::DmaRead));
            }
            reads += 1;
        }
    }
    assert_eq!(writes, 6);
    assert_eq!(reads, 12);
}

#[test]
fn serial_boot_validates_image_and_propagates_spi_errors() {
    let (s, _) = standard();
    let mut bus = SimSpi::default();
    assert_eq!(
        s.run(spi_image(&mut bus, &s, SPI, &[])),
        Err(Invalid::Length(0).into())
    );
    let oversized = vec![3; 128 * 1024 + 1];
    assert_eq!(
        s.run(spi_image(&mut bus, &s, SPI, &oversized)),
        Err(Invalid::Length(oversized.len()).into())
    );
    assert_eq!(bus.bus.messages.len(), 0);
    let bytes = [1, 2, 0xff, 5, 6, 7];
    s.run(spi_image(&mut bus, &s, SPI, &bytes)).unwrap();
    assert_eq!(bus.bus.messages, [(SPI.cs, bytes.to_vec())]);
    bus.inject(Fault::FailAfter(2));
    assert!(s.run(spi_image(&mut bus, &s, SPI, &bytes)).is_err());
    assert_eq!(bus.bus.messages[1].1, bytes[..2]);
    bus.vanish();
    assert_eq!(
        s.run(spi_image(&mut bus, &s, SPI, &bytes)),
        Err(Error::Gone)
    );
}
fn upload(plan: &Removal, bytes: &[u8]) -> Result<(), Kind> {
    let protocol = SPI_CONFIG.protocol;
    let s = Sim::new(UsiModel::new(ModelConfig { protocol }), DMA_BASE);
    let result = s
        .run_within(ms(50), async {
            let mut host =
                Usi::new(Faulty::new(s.mmio(), plan), SPI_CONFIG).map_err(|e| e.bus_kind())?;
            host.start(&s).await.map_err(|e| e.bus_kind())?;
            spi_image(&mut host, &s, SPI, bytes)
                .await
                .map_err(|e| e.bus_kind())?;
            host.stop(&s);
            Ok(())
        })
        .unwrap();
    if result.is_ok() && plan.lost_reads() == 0 {
        s.with_device(|m, _| assert_eq!(m.spi.messages, [(SPI.cs, bytes.to_vec())]));
    }
    let records = s.records();
    assert_eq!(audit::fences(&records, exynos_usi::regs::SPI).next(), None);
    assert_eq!(audit::sync(&records, exynos_usi::regs::SPI).next(), None);
    result
}
#[test]
fn image_crosses_spi_fifo_without_releasing_select() {
    upload(&Removal::after(u64::MAX), &[0x5a; 145]).unwrap();
}
#[test]
fn surprise_removal_at_every_access() {
    let plan = Removal::after(u64::MAX);
    let bytes = b"transfer";
    upload(&plan, bytes).unwrap();
    let n = plan.accesses();
    assert!(n > 20);
    println!("SPI boot {n} accesses");
    for i in 0..=n {
        let plan = Removal::after(i);
        let got = upload(&plan, bytes);
        assert_eq!(
            got,
            if plan.lost_reads() == 0 {
                Ok(())
            } else {
                Err(Kind::Gone)
            },
            "i={i}"
        );
    }
}

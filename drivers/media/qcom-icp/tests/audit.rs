//! Fences, cache maintenance, removal, futures and arguments.
use hw::{
    BusAddr, DmaBuffer, Mmio, NopHal, Window,
    dma::HostDma,
    testing::{ZeroMmio, assert_send},
    time::ms,
};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_icp::{
    Class, Controller, Core, Error, Invalid, MemoryRegion, Property, Region, Result, Timeouts,
    Windows, queue, regs as r,
    wire::{Message, Packet},
};
use qcom_icp_model::{IcpModel, ModelConfig, WATCHDOG};
use sim::{DMA_BASE, Sim};

async fn path<M: Mmio + Clone>(s: &Sim<IcpModel>, m: M) -> Result<usize> {
    let mut c = Controller::<_, _, _, 2, 4>::new(
        Window::new(m.clone(), 0),
        Window::new(m.clone(), WATCHDOG),
        s.alloc(queue::SIZE, 4096),
        Core::Ipe,
        Windows::oneplus_15(Core::Ipe),
        Timeouts::LINUX,
    )?;
    c.start(s).await?;
    let id = c.open(s, Class::RealTime)?;
    c.settle(s, id, |_| {}).await?;
    c.set_io(s, id, s.alloc(64, 64)).map_err(|e| e.0)?;
    c.settle(s, id, |_| {}).await?;
    let mut frame = s.alloc(64, 64);
    let image = s.alloc(64, 64);
    for (i, v) in [image.bus_addr().0 as u32, image.bus_addr().0 as u32, 64]
        .into_iter()
        .enumerate()
    {
        frame.write_u32_le(4 * i, v);
    }
    c.submit(s, id, 1, frame).map_err(|e| e.0)?;
    c.abort(s, id)?;
    c.settle(s, id, |_| {}).await?;
    c.suspend(s, |_| {}).await?;
    s.with_device(|m, _| m.collapse());
    c.resume(s).await?;
    // The registers of the other window follow, which the map below omits.
    let audited = s.records().len();
    s.with_device(|m, _| m.bite());
    let fatal = c.service(s).err().unwrap();
    if fatal == Error::Gone {
        return Err(fatal);
    }
    Ok(audited)
}
fn run(k: u64) -> u64 {
    let s = Sim::new(IcpModel::new(Core::Ipe, ModelConfig::default()), DMA_BASE);
    let plan = Removal::after(k);
    let regs = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(20_000), path(&s, &regs))
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        let mut t = s.records();
        t.truncate(result.unwrap());
        assert_eq!(audit::fences(&t, r::CSR).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&t, r::CSR).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(_) => assert_eq!(plan.lost_reads(), 0, "missed removal after {k}"),
            Err(e) => assert_eq!(e, Error::Gone, "at {k}"),
        }
    }
    plan.accesses()
}
#[test]
fn audit_and_surprise_removal() {
    let count = run(u64::MAX);
    eprintln!("qcom_icp removal sweep over {count} accesses");
    for k in 0..=count {
        run(k);
    }
}

type Memory = HostDma<Vec<u8>>;
fn host(
    addr: u64,
    len: usize,
    timeouts: Timeouts,
) -> Result<Controller<ZeroMmio, Memory, Memory, 4, 32>> {
    Controller::new(
        ZeroMmio,
        ZeroMmio,
        HostDma::new(vec![0; len], BusAddr(addr)),
        Core::Ipe,
        Windows::default(),
        timeouts,
    )
}
#[test]
fn futures_are_send_and_bounded() {
    fn measured<F: Future + Send>(f: &F) -> usize {
        assert_send(f);
        core::mem::size_of_val(f)
    }
    let h = NopHal::new();
    let mut c = host(0x8060_0000, queue::SIZE, Timeouts::LINUX).unwrap();
    let id = {
        let s = Sim::new(IcpModel::new(Core::Ipe, ModelConfig::default()), DMA_BASE);
        let window = |base| Window::new(s.mmio(), base);
        let mut c = Controller::<_, _, Memory, 1, 1>::new(
            window(0),
            window(WATCHDOG),
            s.alloc(queue::SIZE, 4096),
            Core::Ipe,
            Windows::default(),
            Timeouts::LINUX,
        )
        .unwrap();
        s.run_within(ms(100), c.start(&s)).unwrap().unwrap();
        c.open(&s, Class::RealTime).unwrap()
    };
    let start = measured(&c.start(&h));
    let settle = measured(&c.settle(&h, id, |_| {}));
    let suspend = measured(&c.suspend(&h, |_| {}));
    let resume = measured(&c.resume(&h));
    let sizes = [start, settle, suspend, resume];
    eprintln!("qcom_icp future sizes {sizes:?}");
    assert!(sizes.iter().all(|n| *n < 4096));
}
#[test]
fn memory_and_intervals_are_checked() {
    for (addr, len) in [
        (0, queue::SIZE),
        (0x8060_0800, queue::SIZE),
        (0x8060_0000, queue::SIZE - 1),
        (0xfffe_0000, queue::SIZE),
    ] {
        let e = host(addr, len, Timeouts::LINUX).err();
        assert_eq!(e, Some(Invalid::Shared.into()), "{addr:#x}");
    }
    let mut t = Timeouts::LINUX;
    t.abort.poll = core::time::Duration::ZERO;
    let e = host(0x8060_0000, queue::SIZE, t).err();
    assert_eq!(e, Some(Invalid::Interval.into()));
}

proptest! {
    #[test]
    fn region_lists_are_exact(regions in prop::collection::vec(any::<(u32, u32)>(), 0..10)) {
        let list: Vec<_> = regions
            .iter()
            .map(|r| MemoryRegion::Cache(Region::new(r.0, r.1)))
            .collect();
        let p = Packet::property(Core::Ofe, Property::Memory(&list));
        if list.is_empty() || list.len() > 7 {
            prop_assert_eq!(p, Err(Invalid::Regions.into()));
        } else {
            let p = p.unwrap();
            let mut want = vec![20 + 20 * list.len() as u32, 0x1_0003, 1, 14, list.len() as u32];
            for (addr, len) in regions {
                want.extend([4, 2, addr, 0, len]);
            }
            prop_assert_eq!(p.words(), &want[..]);
        }
    }
    #[test]
    fn tokens_come_back(token: u64, request: u64, status: u32) {
        let words = [40, 0x402_000e, 2, token as u32, (token >> 32) as u32,
            request as u32, (request >> 32) as u32, status, 0, 5];
        let Some(Message::Done { tokens, status: got, scratch, .. }) =
            Message::parse(Core::Ofe, &words) else { panic!("not an answer") };
        prop_assert_eq!((tokens, got.0, scratch), ([token, request], status, 5));
        // The other firmware speaks another domain.
        prop_assert_eq!(Message::parse(Core::Ipe, &words), Some(Message::Other(words[1])));
        prop_assert_eq!(Message::parse(Core::Ofe, &words[..7]), None);
    }
}

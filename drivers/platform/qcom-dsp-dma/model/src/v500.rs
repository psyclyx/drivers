//! Exercise Q6 and FastRPC services on DSP loans through SMMUv2 v500.
//!
//! Each invocation supplies a fresh test domain with one stream, guarded
//! IOVA ranges and independently allocated payloads. Firmware transactions
//! use the resulting page translations. Host memory accesses retain their
//! original physical traces. Service tests exercise transport loss
//! independently of the SMMU driver's own MMIO removal sweep.
use hw::{BusAddr, DmaBuffer, Fence, Segment, dma::Remap};
use iommu::{Access, Prot, lease::Mapping};
use probe::{DmaOp, query};
use qcom_dsp_dma::{Controller, Request, Slot, Window};
use sim::{DMA_BASE, Device, DmaAccess, DmaFault, Sim, SimDma};
use smmu_v2::{Config, Controller as Smmu, Domain, Policy, Query, Resume, Stream};
use smmu_v2_model::{BYTES, FIRST, Model, dma_pages};
use std::sync::{Arc, Mutex};

const STREAM: Stream = Stream { id: FIRST, mask: 7 };
const SID: u16 = FIRST + 3;
const MASK: u32 = 0xf;
const STRIDE: u32 = 3 * 4096;
/// Length of each independent loan. The following page is unmapped.
pub const SIZE: u32 = 2 * 4096;
/// Borrowed whole pages with a tagged AVS address or a FastRPC IOVA.
pub type Loan<'a, D> = Remap<&'a mut SimDma<D>>;

/// One translated prefix of a device request. Each part
/// terminates at the request end or the next page boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Transfer {
    /// Index in the submitted array.
    pub slot: usize,
    /// Transfer direction at the device.
    pub access: DmaAccess,
    /// First byte inside the loan.
    pub offset: u32,
    /// Number of bytes in this part.
    pub bytes: u32,
}

/// Verify that the service returned each physical allocation exactly once
/// and in the expected order. Call `clear_trace` just before the release
/// sequence. Supply the loans' `original()` addresses. Every full-buffer
/// sync must follow its own acquire fence with no intervening DMA.
pub fn assert_reclaimed<D: Device>(s: &Sim<D>, expected: &[BusAddr]) {
    let trace = s.records();
    let mut fences = query::fences(&trace);
    let mut accesses = trace
        .iter()
        .enumerate()
        .filter_map(|(n, e)| Some((n, e.record.dma()?)));
    let mut first = 0;
    for &base in expected {
        let (f, kind) = fences.next().expect("acquire fence");
        let (i, d) = accesses.next().expect("return to host");
        assert_eq!(kind, Fence::DmaRead);
        assert!(first <= f && f < i);
        assert_eq!(
            (d.base, d.op, d.offset, d.len),
            (base, DmaOp::SyncForCpu, 0, SIZE as usize)
        );
        first = i + 1;
    }
    assert_eq!(accesses.next(), None);
    assert_eq!(fences.next(), None);
}

fn setup(s: &Sim<Model>) -> (Smmu<sim::SimMmio<Model>>, Domain<SimDma<Model>, 3>) {
    let mut mmu = Smmu::new(s.mmio(), Config::v500(BYTES));
    s.run(mmu.start(s)).unwrap();
    let mut domain = Domain::new(s.alloc(4096, 4096), mmu.domain(1).unwrap()).unwrap();
    for _ in 0..2 {
        assert!(domain.give(s.alloc(4096, 4096)).is_ok());
    }
    s.run(mmu.attach(s, STREAM, &domain, Policy::DEFAULT))
        .unwrap();
    (mmu, domain)
}

fn check_retired(s: &Sim<Model>, mmu: &mut Smmu<sim::SimMmio<Model>>, entry: Mapping) {
    for iova in [entry.iova, entry.iova + entry.len - 1] {
        let query = Query {
            sid: SID,
            iova,
            access: if entry.prot.contains(Prot::READ) {
                Access::Read
            } else {
                Access::Write
            },
            privileged: false,
            instruction: false,
        };
        assert!(s.with_device(|m, cx| m.translate(cx, query)).is_err());
        let fault = mmu.irq_handle().unwrap().take_irq(1).unwrap().unwrap();
        mmu.on_irq(s, fault, Resume::Terminate).unwrap();
    }
}

#[derive(Clone, Copy)]
enum Protocol {
    Audio,
    FastRpc,
}

/// Run an AVS client with independent tagged buffers. Supply a
/// dedicated service simulator without a DMA route. Each entry selects
/// device permissions. Use at most 64 entries and return only after
/// the service released its mappings or confirmed reset and DMA stop.
/// The fixture verifies the controller's translation, permissions and
/// invalidation, and returns the DSP's translated traffic in order.
pub fn audio<D: Device, const N: usize>(
    s: &Sim<D>,
    permissions: [Prot; N],
    run: impl FnOnce([Loan<'_, D>; N]),
) -> Vec<Transfer> {
    exercise(s, permissions, Protocol::Audio, |_, loans| run(loans))
}

/// Run a FastRPC client with the same guards and retirement checks as
/// [audio]. Assign the supplied context-bank number to the client and
/// DSP peer. The buffers present untagged IOVAs to both. The peer must
/// consume and verify the bank on the wire before accessing memory.
pub fn fastrpc<D: Device, const N: usize>(
    s: &Sim<D>,
    permissions: [Prot; N],
    run: impl FnOnce(u8, [Loan<'_, D>; N]),
) -> Vec<Transfer> {
    exercise(s, permissions, Protocol::FastRpc, run)
}

fn exercise<D: Device, const N: usize>(
    s: &Sim<D>,
    permissions: [Prot; N],
    protocol: Protocol,
    run: impl FnOnce(u8, [Loan<'_, D>; N]),
) -> Vec<Transfer> {
    assert!((1..=64).contains(&N));
    let m = Sim::new(Model::default(), DMA_BASE.offset(1 << 26));
    let (mut mmu, mut domain) = setup(&m);
    let bytes = N as u64 * u64::from(STRIDE);
    let window = match protocol {
        Protocol::Audio => Window::audio(0x4000, bytes, u32::from(SID), MASK),
        Protocol::FastRpc => Window::fastrpc(0x4000, bytes, u32::from(SID)),
    }
    .unwrap();
    let routing_tag = match protocol {
        Protocol::Audio => window.tag(),
        Protocol::FastRpc => 0,
    };
    let mut slots = [const { Slot::EMPTY }; N];
    let mut dma = Controller::new(&mut slots, &mut domain, &mut mmu, window).unwrap();
    dma.start(&m).unwrap();
    let mut entries = [Mapping::EMPTY; N];
    let tickets = core::array::from_fn::<_, N, _>(|i| {
        let buffer = s.alloc(SIZE as usize, 4096);
        let pa = buffer.bus_addr().0;
        let iova = window.base() + i as u32 * STRIDE;
        let request = Request::contiguous(iova, permissions[i]);
        let t = dma.reserve(request, buffer).ok().unwrap();
        let installed = m.run(dma.map(&m, t)).unwrap();
        assert_eq!(installed.iova, BusAddr(u64::from(iova)));
        assert_eq!(installed.tagged.0 >> 32, u64::from(window.tag()));
        entries[i] = Mapping {
            iova: installed.iova.0,
            pa,
            len: u64::from(installed.bytes),
            prot: installed.permissions,
        };
        t
    });
    let pages = dma_pages(&m, dma.transport().1, SID, &entries).unwrap();
    let log = Arc::new(Mutex::new(Vec::new()));
    let record = Arc::clone(&log);
    s.with_bus(|bus| {
        bus.set_dma_route(move |request, access| {
            let addr = request.addr.untag32(routing_tag, u64::from(request.len))?;
            let mapped = pages.lookup(Segment::new(addr, request.len), access)?;
            let off = addr.0 as u32 - window.base();
            record.lock().unwrap().push(Transfer {
                slot: (off / STRIDE) as usize,
                access,
                offset: off % STRIDE,
                bytes: mapped.len,
            });
            Some(mapped)
        });
        let address = |iova| BusAddr(iova).with_tag32(routing_tag, 1).unwrap();
        let bad = BusAddr(entries[0].iova)
            .with_tag32(routing_tag ^ 1, 1)
            .unwrap();
        assert_eq!(bus.try_read(bad, &mut [0]), Err(DmaFault::Rejected(bad)));
        for entry in entries {
            if !entry.prot.contains(Prot::WRITE) {
                let addr = address(entry.iova);
                assert_eq!(bus.try_write(addr, &[0]), Err(DmaFault::Rejected(addr)));
            }
        }
        let edge = address(u64::from(window.base() + SIZE));
        assert_eq!(bus.try_write(edge, &[0]), Err(DmaFault::Rejected(edge)));
    });
    let loans = dma.ports(tickets).unwrap().map(|port| match protocol {
        Protocol::Audio => port.tagged().unwrap(),
        Protocol::FastRpc => port.iova().unwrap(),
    });
    run(u8::try_from(window.tag()).unwrap(), loans);
    s.with_bus(sim::Bus::clear_dma_route);
    for (ticket, entry) in tickets.into_iter().zip(entries).rev() {
        assert!(dma.take(ticket).is_err());
        m.run(dma.unmap(&m, ticket)).unwrap();
        check_retired(&m, dma.transport().1, entry);
        assert_eq!(dma.take(ticket).unwrap().bus_addr().0, entry.pa);
    }
    dma.stop(&m).unwrap();
    m.run(mmu.detach(&m, STREAM)).unwrap();
    m.run(mmu.stop(&m)).unwrap();
    Arc::into_inner(log).unwrap().into_inner().unwrap()
}

//! Host-owned register routing and firmware checks.
use exynos_pmu::{
    Error, Fault, Invalid,
    protected::{Mode, Route, Window},
    wire::BASE,
};
use exynos_pmu_model::{Firmware, PmuModel, protected::Routing};
use hw::{ArrayMmio, BusAddr, Mmio, testing::ZeroMmio};
use proptest::prelude::*;
use sim::{DMA_BASE, Sim};
const PA: BusAddr = BusAddr(BASE as u64);
#[test]
fn direct() {
    let route = Routing::new(smccc_model::Model::default);
    let regs = ArrayMmio::<4>::new();
    let w = Window::new(&regs, &route, PA, 16).unwrap();
    w.write64(8, 0x0123_4567_89ab_cdef);
    w.write8(11, 0x55);
    w.write16(12, 0xabcd);
    assert_eq!(regs.read64(8), 0x0123_abcd_55ab_cdef);
    assert_eq!(w.read64(8), regs.read64(8));
    route.select(true);
    w.write32(0, 1);
    assert_eq!(route.error(), Some(Error::Device(Fault::Firmware(-1))));
    assert_eq!(w.read64(8), u64::MAX);
    assert_eq!(regs.read32(0), 0);
}
#[test]
fn latch_fault() {
    let s = Sim::new(PmuModel::default(), DMA_BASE);
    let route = Routing::new(|| Firmware(&s));
    route.select(true);
    let first = Window::new(s.mmio(), &route, PA, 8).unwrap();
    let second = Window::new(s.mmio(), &route, PA, 16).unwrap();
    first.write64(0, 0x1234_5678_9090_aacc);
    assert_eq!(first.read32(4), 0x1234_5678);
    assert_eq!(second.read16(0), 0xaacc);
    s.with_device(|d, _| d.inject(-21));
    first.write64(0, 0);
    assert_eq!(route.mode(), Mode::Failed);
    assert_eq!(route.error(), Some(Error::Device(Fault::Firmware(-21))));
    route.select(false);
    second.write8(1, 0);
    assert_eq!(second.read32(0), u32::MAX);
    assert_eq!(s.mmio().read64(0), 0x1234_5678_9090_aacc);
    s.with_device(|d, _| assert_eq!(d.calls.len(), 3));
}
#[test]
fn invalid_access() {
    let route = Routing::new(smccc_model::Model::default);
    for (pa, n) in [(0, 0), (1, 4), (4, 6), (1u64 << 32, 4), (0xffff_fffc, 8)] {
        assert!(Window::new(ZeroMmio, &route, BusAddr(pa), n).is_err());
    }
    let w = Window::new(ZeroMmio, &route, BusAddr(0xffff_fffc), 4).unwrap();
    assert_eq!(w.read16(3), u16::MAX);
    assert_eq!(route.error(), Some(Error::Invalid(Invalid::Resource)));
    assert_eq!(w.read32(0), u32::MAX);
}
#[test]
fn gone() {
    let s = Sim::new(PmuModel::default(), DMA_BASE);
    let route = Routing::new(|| Firmware(&s));
    route.select(true);
    let regs = Window::new(s.mmio(), &route, PA, 4).unwrap();
    s.with_device(|d, _| d.vanish());
    regs.write32(0, 0);
    assert_eq!(route.error(), Some(Error::Gone));
    assert_eq!(regs.read8(2), u8::MAX);
}
proptest! {
    #[test]
    fn lanes(word in any::<u32>(),low in any::<u8>(),high in any::<u16>(),i in 0..4usize,half in 0..2usize){
        let s=Sim::new(PmuModel::default(),DMA_BASE);
        let route=Routing::new(||Firmware(&s));
        route.select(true);
        let regs=Window::new(s.mmio(),&route,PA,4).unwrap();
        let mut bytes=word.to_le_bytes();
        regs.write32(0,word);
        regs.write8(i,low);
        bytes[i]=low;
        prop_assert_eq!(regs.read32(0),u32::from_le_bytes(bytes));
        regs.write16(2*half,high);
        bytes[half*2..half*2+2].copy_from_slice(&high.to_le_bytes());
        prop_assert_eq!(regs.read32(0),u32::from_le_bytes(bytes));
    }
    #[test]
    fn extent(base in prop_oneof![any::<u64>(),0..1u64<<32],n in 0..8192usize){
        let route=Routing::new(smccc_model::Model::default);
        let ok=base.is_multiple_of(4)&&n.is_multiple_of(4)&&n>0&&u128::from(base)+n as u128<=1<<32;
        prop_assert_eq!(Window::new(ZeroMmio,route,BusAddr(base),n).is_ok(),ok);
    }
}

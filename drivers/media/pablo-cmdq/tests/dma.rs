//! Common DMA channels over APB and the C-loader.
mod common;
use common::*;
use hw::{BusAddr, Reg};
use pablo_cmdq::{
    Controller, Frame, Program, Result, Sink,
    dma::{self, Channel, Yuv},
    wire::Addressing,
};
use pablo_cmdq_model::{Engine, ModelConfig, Registers, Shot};
use proptest::prelude::*;

const BASE: Reg<u32> = Reg::new(0x2000);
struct ProgramBank(Addressing);
impl Program for ProgramBank {
    fn emit(&self, out: &mut impl Sink) -> Result<()> {
        let c = Channel::new(BASE, self.0)?;
        c.write(out, dma::DATA_FORMAT, Yuv::P010Vu.field())?;
        let slots = if self.0 == Addressing::Bits36 { 8 } else { 16 };
        for plane in 0..3 {
            for slot in 0..slots {
                let origin = u64::from(plane) * 0x10000
                    + u64::from(slot)
                    + if slots == 8 { 0xf_0000_0000 } else { 0 };
                c.image(out, plane, slot, BusAddr(origin))?;
                if plane < 2 {
                    c.header(out, plane, slot, BusAddr(origin + 0x123))?;
                }
            }
        }
        Ok(())
    }
}

struct Check(Addressing);
impl Engine for Check {
    fn execute(&mut self, _: &mut sim::Ctx, r: &Registers, _: Shot) -> pablo_cmdq::Masks {
        let slots = if self.0 == Addressing::Bits36 { 8 } else { 16 };
        assert_eq!(r.read(Reg::new(0x2010)), 33 << 8);
        for plane in 0..3 {
            for slot in 0..slots {
                let origin = u64::from(plane) * 0x10000
                    + u64::from(slot)
                    + if slots == 8 { 0xf_0000_0000 } else { 0 };
                assert_eq!(r.image(BASE, self.0, plane, slot), Some(BusAddr(origin)));
                assert_eq!(
                    r.header(BASE, self.0, plane, slot),
                    (plane < 2).then_some(BusAddr(origin + 0x123))
                );
            }
            assert_eq!(r.image(BASE, self.0, plane, slots), None);
        }
        pablo_cmdq::Masks::default()
    }
}

#[test]
fn all_reader_and_writer_pointers() {
    for width in [Addressing::Bits32, Addressing::Bits36] {
        for dma in [false, true] {
            let model = ModelConfig::default();
            let s = sim::Sim::new(
                pablo_cmdq_model::Model::with_engine(model, Check(width)),
                sim::DMA_BASE,
            );
            let loader = dma.then(|| {
                let b = s.alloc(1280, 64);
                s.with_device(|m, _| m.map_loader(&b));
                (b, model.register_base)
            });
            let mut c = Controller::mapped(s.mmio(), loader, cfg()).unwrap();
            s.run(c.start(&s)).unwrap();
            c.submit(&s, Frame::single(5), &ProgramBank(width)).unwrap();
            s.run(c.wait(&s)).unwrap();
            s.run(c.stop(&s)).unwrap();
            assert_eq!(c.into_buffer().is_some(), dma);
        }
    }
}

#[derive(Default)]
struct Recording(Vec<(usize, u32)>);
impl Sink for Recording {
    fn write(&mut self, r: Reg<u32>, v: u32) -> Result<()> {
        self.0.push((r.offset, v));
        Ok(())
    }
    fn consecutive(&mut self, base: Reg<u32>, words: &[u32]) -> Result<()> {
        for (index, &word) in words.iter().enumerate() {
            self.write(base.at(index, 4), word)?;
        }
        Ok(())
    }
    fn repeat(&mut self, _: Reg<u32>, _: &[u32]) -> Result<()> {
        unreachable!()
    }
}

proptest! {
    #[test]
    fn pointer_slots(plane in 0_u8..5,slot in 0_u8..20,addr in 0_u64..(1<<37),wide in any::<bool>(),header in any::<bool>()){
        let c=Channel::new(BASE,if wide{Addressing::Bits36}else{Addressing::Bits32}).unwrap();
        let mut log=Recording::default();
        let result=if header{c.header(&mut log,plane,slot,BusAddr(addr))}else{c.image(&mut log,plane,slot,BusAddr(addr))};
        let bits=if wide{36}else{32};
        prop_assert_eq!(result.is_ok(),plane<(if header{2}else{3})&&slot<(if wide{8}else{16})&&addr<(1<<bits));
        if result.is_ok(){
            let offset=(if header{0x2110}else{0x2050})+usize::from(plane)*64+usize::from(slot)*4;
            prop_assert_eq!(log.0.len(),1+usize::from(wide));
            prop_assert_eq!(log.0[0],(offset,u32::try_from(addr>>if wide{4}else{0}).unwrap()));
            if wide{prop_assert_eq!(log.0[1],(offset+32,u32::try_from(addr%16).unwrap()));}
        }else{prop_assert!(log.0.is_empty());}
    }
    #[test]
    fn window_never_escapes(offset in prop_oneof![0_usize..0x10500,any::<usize>()],relative in prop_oneof![0_usize..0x200,any::<usize>()]){
        let channel=Channel::new(Reg::new(offset),Addressing::Bits36);
        prop_assert_eq!(channel.is_ok(),(0x1000..=0xfe70).contains(&offset)&&offset.is_multiple_of(4));
        if let Ok(c)=channel{
            prop_assert_eq!(c.reg(Reg::new(relative)).is_ok(),relative<0x190&&relative.is_multiple_of(4));
        }
    }
}

#[test]
fn reconstruction_requires_a_proportional_enlargement() {
    use pablo_cmdq::detail::Detail;
    for bad in [
        [16, 16],
        [16, 32],
        [18, 20],
        [17, 17],
        [42, 42],
        [u32::MAX, 0],
    ] {
        assert!(Detail::new([16, 16], bad).is_none());
    }
    assert!(Detail::new([14, 16], [28, 32]).is_none());
    assert!(Detail::new([4098, 4098], [8196, 8196]).is_none());
    assert!(Detail::new([4096, 8192], [8192, 16384]).is_none());
    let edge = Detail::new([16, 16], [40, 40]).unwrap();
    assert_eq!(edge.pitch(), 48);
    assert_eq!(edge.bytes(), 1920);
    assert_eq!(edge.expansion(), 419_430);
    assert_eq!(edge.reduction(), 2_621_440);
    assert!(Detail::new([4096, 8190], [8192, 16380]).is_some());
}

proptest! {
    #[test]
    fn common_detail_dma(w in 8_u32..2049,h in 8_u32..4096,page in 1_u32..0x0010_0000) {
        use pablo_cmdq::detail::{Detail,End};
        let detail=Detail::new([w*2,h*2],[w*4,h*4]).unwrap();
        let base=page<<12;
        let pointer=BusAddr(u64::from(base));
        for (mode,end) in [(Addressing::Bits32,End::Writer),(Addressing::Bits36,End::Reader)] {
            let ch=Channel::new(BASE,mode).unwrap();
            let mut record=Recording::default();
            detail.emit(&mut record,ch,end,pointer).unwrap();
            let read=|n|record.0.iter().find(|(off,_)| *off==BASE.offset+n).map(|(_,v)|*v);
            prop_assert_eq!(read(0),Some(1));
            prop_assert_eq!(read(0x20),Some(w*4));
            prop_assert_eq!(read(0x24),Some(h*4));
            prop_assert_eq!(read(0x28),Some((w*4+15)&!15));
            prop_assert_eq!(read(0x3c),Some(1));
            if end==End::Reader {
                prop_assert_eq!(read(0x4c),Some(0x70));
                prop_assert_eq!(read(0x50),Some(base>>4));
                prop_assert_eq!(read(0x70),Some(0));
                prop_assert_eq!(read(0x110),Some(base>>4));
            }else{
                prop_assert_eq!(read(0x4c),Some(0x40));
                prop_assert_eq!(read(0x50),Some(base));
                prop_assert_eq!(read(0x70),None);
                prop_assert_eq!(read(0x110),None);
            }
        }
    }
}

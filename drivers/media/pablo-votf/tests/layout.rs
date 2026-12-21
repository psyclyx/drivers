//! Every port and module layout, packet fields and checked arithmetic.
mod common;
use common::*;
use hw::time::us;
use pablo_votf::{Endpoint, Module, Rate, Route, Service, Sink};
use proptest::prelude::*;

const MODULES: [Module; 5] = [
    Module::Server0x4,
    Module::Server2x2,
    Module::Server3x1,
    Module::Server16x16,
    Module::Agent6x4,
];

#[test]
fn exercise_every_port_against_absolute_sfr_layout() {
    for module in MODULES {
        let mut cfg = cfg();
        cfg.nodes[0].wrapper = false;
        cfg.nodes[0].module = module;
        let s = world_with(cfg);
        let mut c = host(&s, cfg);
        s.run(c.start(&s)).unwrap();
        let rate = if module.agent() {
            Rate::packed(16, 12, 2, 2)
        } else {
            Rate::lines(2, 2)
        };
        for id in 0..module.writers().max(module.readers()) {
            let side = Endpoint::new(A, id);
            let peer = Endpoint::new(B, id);
            let forward = Service {
                route: Route::new(side, peer),
                writer: Some(rate),
                reader: Some(Sink::new(Rate::lines(2, 2), 4)),
            };
            let reverse = Service {
                route: Route::new(peer, side),
                writer: Some(Rate::lines(2, 2)),
                reader: Some(Sink::new(rate, 4)),
            };
            for (job, count) in [(forward, module.writers()), (reverse, module.readers())] {
                if id >= count {
                    continue;
                }
                c.connect(&s, job).unwrap();
                let size = if module.agent() && job.route.source.ip == A {
                    96
                } else {
                    4
                };
                s.with_device(|m, cx| m.transmit(cx, job.route.source, size).unwrap());
                s.advance(us(4));
                s.with_device(|m, _| {
                    let frame = m.done().last().unwrap();
                    assert_eq!(frame.route, job.route);
                    assert_eq!(frame.tokens, 2);
                });
                s.run(c.disconnect(&s, job.route)).unwrap();
            }
        }
        s.run(c.stop(&s)).unwrap();
    }
}
#[test]
fn first_tokens_frame_and_page_edges() {
    for module in MODULES {
        assert_eq!(module.writer(module.writers()), None);
        assert_eq!(module.reader(module.readers()), None);
    }
    assert_eq!(Module::Server16x16.writer(9).unwrap().0.offset, 0x200);
    assert_eq!(Module::Server16x16.reader(15).unwrap().0.offset, 0x600);
    assert_eq!(Module::Agent6x4.writer(5).unwrap().0.offset, 0x300);
    let agent = Module::Agent6x4;
    assert!(Rate::packed(u16::MAX, 8, 16, 1).token(agent).is_ok());
    assert!(Rate::packed(32768, 8, 32, 1).token(agent).is_err());
    assert!(Rate::packed(11, 10, 2, 1).token(agent).is_err());
    let good = Sink::new(Rate::packed(32768, 8, 1, 1), 32767);
    assert_eq!(good.sizes(agent).unwrap().frame, 0x3fff_8000);
    assert!(
        Sink {
            height: 32768,
            ..good
        }
        .sizes(agent)
        .is_err()
    );
    assert!(
        Sink {
            first: Some(0),
            ..good
        }
        .sizes(agent)
        .is_err()
    );
    assert!(
        Sink {
            crop: Some(4096),
            ..good
        }
        .sizes(agent)
        .is_err()
    );
}
proptest! {
 #[test]
 fn wire_ids(source in any::<u16>(),destination in any::<u16>(),tx in 0u8..32,rx in 0u8..32){
 let r=Route::new(Endpoint::new(source,tx),Endpoint::new(destination,rx));
 prop_assert_eq!(r.rejection().is_ok(),tx<16&&rx<16);
 if let Ok(v)=r.rejection(){
 let [lo,hi]=destination.to_le_bytes();
 prop_assert_eq!(v.to_le_bytes(),[(rx<<4)|tx,10,lo,hi]);
 prop_assert_eq!(r.destination.destination().unwrap(),u32::from(destination)*16+u32::from(rx));
 }
 }

 #[test]
 fn packed_sizes(width in 1u16..=u16::MAX,bits in 1u8..65,lines in 1u16..=1024,height in 1u16..=u16::MAX,limit in any::<u8>()){
 let rate=Rate::packed(width,bits,lines,limit);
 let word=|n:u16|u64::from(width)*u64::from(bits)*u64::from(n);
 let token=word(lines);
 let frame=word(height);
 let valid=token%8==0&&frame%8==0&&token<8*1_048_576&&frame<8*1_073_741_824&&limit!=0;
 let sizes=Sink::new(rate,height).sizes(Module::Agent6x4);
 prop_assert_eq!(sizes.is_ok(),valid);
 if let Ok(s)=sizes{
 prop_assert_eq!(u64::from(s.frame)*8,frame);
 prop_assert_eq!(u64::from(s.token)*8,token);
 prop_assert_eq!(s.first,s.token);
 }
 }
}

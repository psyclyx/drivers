//! Independent supply routing and timing under shared operation.
use fixed_regulator::{Controller, Timing};
use fixed_regulator_model::{Model, ModelConfig};
use hw::time::ms;
use proptest::prelude::*;
use regulator::{Level, Manager};
use sim::{DMA_BASE, FlatRegs, Sim};
proptest! {
    #[test]
    fn votes(low:bool,start in 0u64..100,off in 0u64..100,latency in 0u64..20,changes in prop::collection::vec((0usize..4,any::<bool>(),0u64..20),1..32)){
        let s=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut pins=Model::new(ModelConfig{active_low:low,initial:false,latency:ms(latency),timing:Timing{startup:ms(start),off_on:ms(off)}});
        let mut c=Controller::new(pins.resource()).unwrap();
        s.run(c.start(&mut pins,&mut (),&s)).unwrap();
        let mut manager=Manager::<4>::new();
        let mut votes=[false;4];
        let mut state=false;
        let mut transitions=0;
        for (id,on,elapsed) in changes{
            s.advance(ms(elapsed));
            let mut provider=c.port(&mut pins);
            let mut client=manager.port(&mut provider,id).unwrap();
            s.run(client.level(&mut (),&s,u16::from(on))).unwrap();
            votes[id]=on;
            let next=votes.into_iter().any(core::convert::identity);
            transitions+=usize::from(state!=next);
            state=next;
            prop_assert_eq!(pins.ready(s.now()),next);
            prop_assert_eq!(pins.violations,0);
            prop_assert_eq!(pins.transitions.len(),transitions);
            prop_assert_eq!(pins.pins.levels()[0],next^low);
        }
    }
}

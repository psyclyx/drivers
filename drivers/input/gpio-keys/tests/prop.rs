//! Edge polarity and stable-state model.
use gpio::Trigger;
use gpio_keys::{Controller, Wake};
use gpio_keys_model::{Model, ModelConfig};
use hw::time::ms;
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

proptest! {
    #[test]
    fn wake_trigger(low:bool,old:bool,new:bool){
        let was=old^low;
        let now=new^low;
        prop_assert_eq!(Wake::Assert.trigger(low).unwrap().asserted(old,new),!was&&now);
        prop_assert_eq!(Wake::Release.trigger(low).unwrap().asserted(old,new),was&&!now);
        prop_assert_eq!(Wake::Any.trigger(low),Some(Trigger::Both));
    }
    #[test]
    fn burst(low:bool,events in prop::collection::vec((0u64..10,any::<bool>()),1..40),debounce in 0u64..20){
        let s=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut pins=Model::new(ModelConfig{active_low:[low],delay:ms(0)});
        let mut cfg=pins.buttons([99]);
        cfg.buttons[0].debounce=ms(debounce);
        let mut c=Controller::new(cfg).unwrap();
        s.run(c.start(&mut pins,&mut (),&s)).unwrap();
        let mut stable=false;
        let mut physical=false;
        let mut quiet=0;
        for (interval,level) in events{
            s.advance(ms(interval));
            quiet+=interval;
            let event=s.run(c.service(&mut pins,&mut (),&s)).unwrap()[0];
            let expected=if quiet>=debounce && physical!=stable{
                stable=physical;
                cfg.buttons[0].event(stable)
            }else{None};
            prop_assert_eq!(event,expected);
            if pins.press(0,level,c.route(0).unwrap()){
                c.on_irq(0,s.now()).unwrap();
                physical=level;
                quiet=0;
            }
        }
        s.advance(ms(debounce));
        s.run(c.service(&mut pins,&mut (),&s)).unwrap();
        prop_assert_eq!(c.pressed(0),Ok(physical));
    }
}

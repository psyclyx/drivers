//! Independent flow windows and directory updates.
use hw::NopHal;
use proptest::prelude::*;
use qcom_qrtr::{Address, Config, Controller, Endpoint, Event, Service, Slot, flow};
use qcom_qrtr_model::Model;
use qrtr::{Command, Server};
use std::collections::BTreeMap;
proptest! {
    #[test]
    fn pending(p in any::<u8>()){
        let want=if p>=10{None}else{Some((p+1,p==4))};
        prop_assert_eq!(flow::next(p),want);
    }
    #[test]
    fn registrations(events in prop::collection::vec((1u32..6,0u32..20),0..32)){
        let h=NopHal::new();
        let mut model=Model::new(1,6);
        let mut rx=[0;64];let mut tx=[0;64];let mut b=[0;16];let mut slots=[Slot::new(&mut b)];
        let mut ep=[Endpoint::new(15,&mut slots)];
        let mut ctrl=Controller::<5,1>::new(&mut ep,&mut rx,&mut tx,Config::new(1)).unwrap();
        ctrl.begin(&h).unwrap();
        for _ in 0..4{if ctrl.pump(&h,&mut model).unwrap()==Event::Idle{break}}
        let mut map=BTreeMap::new();
        for (port,id) in events{
            let address=Address::new(6,port);
            if id==0{
                model.control(Command::DelClient(address));map.remove(&port);
            }else{
                model.control(Command::NewServer(Server{service:Service{id,instance:1},address}));
                map.insert(port,id);
            }
            ctrl.pump(&h,&mut model).unwrap();
            let got=ctrl.servers().map(|s|(s.address.port,s.service.id)).collect::<BTreeMap<_,_>>();
            prop_assert_eq!(&got,&map);
        }
    }
}

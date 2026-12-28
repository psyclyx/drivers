//! WASI demo: lend memory to another machine and take it back.
use gunyah::{Buffers, Receiver, Rm, Sender, Timeouts};
use gunyah_model::{Model, PEER, Port, RM_RECEIVE, RM_SEND};
use gunyah_rm::mem::{Access, Parcel, READ, Range, TAG_MEM_BUF, Tell, Transfer};
use sim::{DMA_BASE, Sim};
fn main() {
    let sim = Sim::new(Model::default(), DMA_BASE);
    let port = Port::new(&sim);
    let (mut request, mut reply, mut event) = ([0; 1024], [0; 1024], [0; 1024]);
    let buf = Buffers {
        request: &mut request,
        reply: &mut reply,
        event: &mut event,
    };
    let tx = Sender::new(port.clone(), RM_SEND);
    let rx = Receiver::new(port.clone(), RM_RECEIVE);
    let show = |e: gunyah_rm::event::Event<'_>| println!("{e:x?}");
    let mut rm = Rm::new(tx, rx, buf, Timeouts::DEFAULT, show).expect("client");
    let parcel = Parcel {
        io: false,
        label: 1,
        access: &[Access {
            vmid: PEER,
            rights: READ,
        }],
        ranges: &[Range {
            base: 0x8000_0000,
            size: 0x1000,
        }],
        attributes: &[],
    };
    sim.run(async {
        let vmid = rm.start(&sim).await.expect("start");
        let handle = rm
            .give(&sim, Transfer::Lend, &parcel, true)
            .await
            .expect("lend");
        rm.notify(&sim, handle, Tell::Shared(&[PEER]), TAG_MEM_BUF)
            .await
            .expect("notify");
        println!("machine {vmid} lent parcel {handle:#x}");
        sim.with_device(|m, _| {
            m.use_memory(handle, true);
            m.use_memory(handle, false);
        });
        rm.reclaim(&sim, handle, true).await.expect("reclaim");
        println!("parcel is back");
    });
}

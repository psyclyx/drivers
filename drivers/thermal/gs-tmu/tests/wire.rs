//! ABI, circular trace wrap and cancellation recovery.
use gs_tmu::{
    Controller, Error, Fault,
    trace::{self, Snapshot},
    wire::{Op, Request},
};
use gs_tmu_model::Plugin;
use hw::{NopHal, hal::block_on};
use ipc::Rpc;
use proptest::prelude::*;
#[test]
fn rotated_trace() {
    let mut words = vec![0; trace::words(4)];
    assert!(Snapshot::new(&words, 4).is_err());
    words[0] = 4;
    words[1] = 0x5a55_4d41;
    assert!(Snapshot::new(&words, 3).is_err());
    for i in 0..trace::SAMPLES {
        let base = 2 + 6 * i;
        words[base] = ((i + 3) % trace::SAMPLES) as u32 + 1;
        words[base + 2] = 0x5041_0301;
        words[base + 3] = 0xfefe_1234;
        words[base + 4] = 0xff03_0018;
        words[base + 5] = 0xdead_beef;
    }
    let pos = 2 + 6 * trace::SAMPLES;
    words[pos + 6] = 0x0055_4703;
    words[pos + 7] = 0x5678;
    words[pos + 8] = 0x1107_0204;
    words[pos + 9] = 99;
    let t = Snapshot::new(&words, 4).unwrap();
    let row = t.sample(0).unwrap();
    assert_eq!(row.current.control, 80);
    assert_eq!(row.current.temperature, 65);
    assert_eq!(row.current.state, 3);
    assert_eq!(row.current.pid, 0x1234);
    assert_eq!(row.integral, 0xdead_beef);
    assert_eq!(row.proportional, 0xff03);
    assert_eq!(t.pressure().pressure, [7, 17, 99]);
    assert_eq!(t.current(3).unwrap().temperature, 71);
    assert_eq!(t.current(3).unwrap().pid, 0x5678);
    assert!(t.current(4).is_err());
    assert!(t.sample(usize::MAX).is_none());
    assert!(t.since(1).map(|x| x.timestamp).eq(2..=240));
}
#[test]
fn status_and_reply_validation() {
    let r = Request::new(Op::Read, 4);
    assert_eq!(
        r.reply([0, 0x0004_ff02, 0, 0]),
        Err(Error::Device(Fault::Status(-1)))
    );
    assert_eq!(r.reply([0, 2, 0, 0]), Err(Error::Device(Fault::Reply(2))));
    assert!(r.reply([0, 0x0004_0001, 0, 0]).is_err());
}
struct Delayed(Plugin);
impl Rpc<4> for Delayed {
    type Error = hw::Kind;
    async fn call<H: hw::Sleep + hw::Diag + ?Sized>(
        &mut self,
        h: &H,
        words: [u32; 4],
    ) -> Result<[u32; 4], hw::Kind> {
        let reply = self.0.call(h, words).await?;
        if words[1] == 0x0300_0035 {
            core::future::pending::<()>().await;
        }
        Ok(reply)
    }
}
#[test]
fn cancel_between_latch_and_reply() {
    use core::{
        pin::pin,
        task::{Context, Waker},
    };
    let mut link = Delayed(Plugin::new(1));
    let mut p = Controller::new(1).unwrap();
    block_on(p.start(&mut link, &NopHal), || panic!()).unwrap();
    {
        let mut zone = p.zone(&mut link, &NopHal, 0).unwrap();
        let mut future = pin!(zone.residency());
        assert!(
            future
                .as_mut()
                .poll(&mut Context::from_waker(Waker::noop()))
                .is_pending()
        );
    }
    assert!(link.0.sensors[0].frozen);
    assert!(p.zone(&mut link, &NopHal, 0).is_err());
    block_on(p.thaw(&mut link, &NopHal), || panic!()).unwrap();
    assert!(!link.0.sensors[0].frozen);
}
proptest! {
    #[test]
    fn requests_keep_all_bits(zone:u8,sub:u8,index:u8,data:u64){
        let req=Request{op:Op::SetBuckets,zone,sub,index,data};
        let [tag,header,lo,hi]=req.words();
        prop_assert_eq!(tag,0);
        prop_assert_eq!(header.to_le_bytes(),[0x33,index,zone,sub]);
        prop_assert_eq!(u64::from(lo)|(u64::from(hi)<<32),data);
    }
}

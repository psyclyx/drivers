//! Coordinated invalidation of one translation tree.
use hw::{Kind, NopHal, error::BusError, testing::assert_send, time::ms};
use iommu::{
    Access, Domain, Invalidate, Prot,
    inv::{Group, GroupError, complete},
    lease::{Error, Lease, Mapping},
};
use iommu_model::{Channel, Space};
use sim::{DMA_BASE, FlatRegs, Sim};

const PLAN: [Mapping; 1] = [Mapping {
    iova: 4096,
    pa: 0x7000,
    len: 4096,
    prot: Prot::READ,
}];

#[test]
fn no_empty_barrier_and_separately_owned_channels_are_send() {
    assert!(Group::<Channel>::new(&mut []).is_none());
    let (mut a, mut b) = (Channel::default(), Channel::default());
    let mut refs = [&mut a, &mut b];
    let mut group = Group::new(&mut refs).unwrap();
    let mut domain = Space::default();
    let h = NopHal::new();
    let token = domain
        .map(&h, 4096, 0x2000, 4096, Prot::RW)
        .unwrap()
        .unwrap();
    let f = group.invalidate(&h, &token);
    assert_send(&f);
    assert!(size_of_val(&f) < 1024);
}

#[test]
fn failure_pins_pages_and_index_until_every_member_has_completed() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    for bad in 0..3 {
        let mut d = Space::default();
        let mut channels = [Channel::default(), Channel::default(), Channel::default()];
        channels[bad].fail = true;
        let mut lease = Lease::new(&d, &PLAN).unwrap();
        {
            let mut group = Group::new(&mut channels).unwrap();
            let err = h.run(lease.activate(&h, &mut d, &mut group)).unwrap_err();
            assert_eq!(
                err,
                Error::Invalidate(
                    0,
                    GroupError {
                        index: bad,
                        error: Kind::Device
                    }
                )
            );
            assert_eq!(err.bus_kind(), Kind::Device);
            assert!(lease.pending());
            assert_eq!(d.translate(4096, Access::Read), None);
            assert_eq!(group.interrupted(), Some(bad));
            assert!(!group.interrupted_mut().unwrap().fail);
            h.run(lease.activate(&h, &mut d, &mut group)).unwrap();
            assert_eq!(group.interrupted(), None);
            assert!(group.interrupted_mut().is_none());
            assert!(lease.active());
            assert_eq!(d.translate(4096, Access::Read), Some(0x7000));
            h.run(lease.release(&h, &mut d, &mut group)).unwrap();
            assert!(lease.is_clear());
        }
        assert_eq!(d.done.len(), 2);
        for (i, channel) in channels.iter().enumerate() {
            let n = usize::from(i < bad);
            assert_eq!(channel.log.len(), 2 + n);
            assert_eq!(channel.log[n..], d.done);
        }
    }
}

#[test]
fn cancelled_unmap_identifies_the_channel_without_losing_the_token() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut d = Space::default();
    let mut channels = [Channel::default(), Channel::default(), Channel::default()];
    let mut token = d.map(&h, 4096, 0x3000, 4096, Prot::WRITE).unwrap();
    h.run(complete(
        &h,
        &mut d,
        &mut Group::new(&mut channels).unwrap(),
        &mut token,
    ))
    .unwrap();
    token = Some(d.unmap(4096, 4096).unwrap());
    channels[1].delay = ms(5);
    let mut group = Group::new(&mut channels).unwrap();
    assert!(
        h.run_within(ms(1), complete(&h, &mut d, &mut group, &mut token))
            .is_none()
    );
    assert_eq!(group.interrupted(), Some(1));
    assert_eq!(d.pending(), token);
    assert_eq!(d.translate(4097, Access::Write), Some(0x3001));
    group.interrupted_mut().unwrap().delay = ms(0);
    h.run(complete(&h, &mut d, &mut group, &mut token)).unwrap();
    assert_eq!(group.interrupted(), None);
    assert_eq!(token, None);
    assert_eq!(d.translate(4097, Access::Write), None);
    assert_eq!(d.done.len(), 2);
    assert_eq!(channels.map(|c| c.log.len()), [3, 2, 2]);
}

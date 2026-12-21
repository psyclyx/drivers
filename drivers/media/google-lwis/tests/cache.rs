//! Physical cache ownership through the service interface and ACPM.
use google_lwis::platform::slc::{Cache, Partition};
const TABLE: [Partition<u16>; 3] = [
    Partition {
        key: 9,
        id: 5,
        kib: 2,
    },
    Partition {
        key: 10,
        id: 6,
        kib: 2,
    },
    Partition {
        key: 11,
        id: 7,
        kib: 4,
    },
];
use google_lwis::{
    Fault, Invalid,
    platform::slc::{Service, select},
};
use google_lwis_model::platform::{Fault as Injection, Services};
use gs_acpm::{Kind as ChannelKind, regs::MBOX};
use gs_acpm_model::{Firmware, bind};
use gs_slc::{Controller as Slc, Granule, Partition as Key};
use gs_slc_model::Plugin;
use hw::{
    Diag, Kind, Sleep,
    error::BusError,
    time::{ms, us},
};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn best_fit_whole_byte_capacity_and_stale_generation() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Services::default();
    let mut c = Cache::new(1, &TABLE).unwrap();
    let large = s.run(c.acquire(&mut p, &s, 2049)).unwrap();
    assert_eq!(large.slot(), 2);
    assert_eq!(large.id(), 7);
    assert_eq!(large.bytes(), 2049);
    assert_eq!(c.partition(large), Ok(TABLE[2]));
    assert_eq!(c.granted(large), Ok(None));
    assert_eq!(c.resize(11, 1024), Some(large));
    assert_eq!(c.granted(large), Ok(Some(1024)));
    let first = s.run(c.acquire(&mut p, &s, 1)).unwrap();
    let second = s.run(c.acquire(&mut p, &s, 2048)).unwrap();
    assert_eq!((first.slot(), second.slot()), (0, 1));
    assert_eq!(p.partitions(), [11, 9, 10]);
    assert_eq!(c.busy(), 7);
    assert_eq!(
        s.run(c.acquire(&mut p, &s, 1)),
        Err(Invalid::Allocation(1).into())
    );
    s.run(c.release(&mut p, &s, first)).unwrap();
    let next = s.run(c.acquire(&mut p, &s, 1)).unwrap();
    assert_ne!(first, next);
    assert_eq!(
        s.run(c.release(&mut p, &s, first)),
        Err(Invalid::Lease.into())
    );
    assert_eq!(c.granted(first), Err(Invalid::Lease.into()));
    s.run(c.stop(&mut p, &s)).unwrap();
    assert_eq!(c.busy(), 0);
    assert_eq!(p.partitions().len(), 0);
    assert_eq!(c.resize(11, 0), None);
}

#[test]
fn partition_table_must_be_distinct_and_sorted() {
    let first = TABLE[0];
    for invalid in [
        &[TABLE[2], first][..],
        &[first, first],
        &[first, Partition { id: 5, ..TABLE[1] }],
        &[first, Partition { key: 9, ..TABLE[1] }],
        &[Partition { kib: 0, ..first }],
        &[first; 17],
        &[],
    ] {
        assert_eq!(
            Cache::new(0, invalid).err(),
            Some(Invalid::Partitions.into())
        );
    }
    assert_eq!(select(&TABLE, 0, u64::MAX), None);
    assert_eq!(select(&TABLE, 0, 0), None);
}

#[test]
fn interrupted_enable_and_disable_restore_previous_firmware_state() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut p = Services::default();
    p.delay = ms(1);
    let mut c = Cache::new(2, &TABLE).unwrap();
    assert!(s.run_within(us(50), c.acquire(&mut p, &s, 1)).is_none());
    assert_eq!(c.pending(), Some(0));
    assert_eq!(c.busy(), 0);
    assert_eq!(p.partitions(), [9]);
    assert_eq!(
        s.run(c.acquire(&mut p, &s, 1)),
        Err(Invalid::Pending.into())
    );
    s.run(c.recover(&mut p, &s)).unwrap();
    assert_eq!(p.partitions().len(), 0);
    let lease = s.run(c.acquire(&mut p, &s, 1)).unwrap();
    p.inject(Injection {
        attempt: 3,
        applied: true,
        kind: Kind::Device,
    });
    assert_eq!(
        s.run(c.release(&mut p, &s, lease)),
        Err(Fault::Cache(Kind::Device).into())
    );
    assert_eq!(c.busy(), 1);
    assert_eq!(p.partitions().len(), 0);
    s.run(c.recover(&mut p, &s)).unwrap();
    assert_eq!(p.partitions(), [9]);
    s.run(c.release(&mut p, &s, lease)).unwrap();
}

struct Provider<B> {
    cache: Slc,
    channel: B,
}
impl<B: ipc::Rpc<8>> Service<Key> for Provider<B> {
    type Error = gs_slc::Error;
    async fn set<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        key: Key,
        enabled: bool,
    ) -> Result<(), Self::Error> {
        if enabled {
            self.cache.enable(&mut self.channel, h, key).await
        } else {
            self.cache.disable(&mut self.channel, h, key).await
        }
    }
}
fn kind(e: impl BusError) -> Kind {
    e.bus_kind()
}
fn integration(k: u64) -> u64 {
    let mut fw = Firmware::new(Plugin::default());
    fw.add(4, ChannelKind::Queue, 8, 8, true);
    let s = Sim::new(fw, DMA_BASE);
    let plan = Removal::after(k);
    let m = Faulty::new(s.mmio(), &plan);
    let result = s
        .run_within(ms(500), async {
            let mut acpm = bind(&m, gs_acpm_model::CONFIG).map_err(kind)?;
            acpm.start(&s).map_err(kind)?;
            {
                let channel = acpm.channel::<8, _>(4, &s).map_err(kind)?;
                let mut provider = Provider {
                    cache: Slc::new(Granule::Kib8),
                    channel,
                };
                provider
                    .cache
                    .start(&mut provider.channel, &s)
                    .await
                    .map_err(kind)?;
                let key = provider
                    .cache
                    .allocate(&mut provider.channel, &s, gs_slc_model::CONFIG)
                    .await
                    .map_err(kind)?;
                let table = [Partition {
                    key,
                    id: u16::from(key.id()),
                    kib: 256,
                }];
                let mut client = Cache::new(0, &table).unwrap();
                let lease = client
                    .acquire(&mut provider, &s, 200_000)
                    .await
                    .map_err(kind)?;
                let resize = provider
                    .cache
                    .check(&mut provider.channel, &s)
                    .await
                    .map_err(kind)?
                    .unwrap();
                assert_eq!(
                    client.resize(resize.partition.unwrap(), resize.bytes),
                    Some(lease)
                );
                assert_eq!(client.granted(lease), Ok(Some(262_144)));
                client
                    .release(&mut provider, &s, lease)
                    .await
                    .map_err(kind)?;
                let zero = provider
                    .cache
                    .check(&mut provider.channel, &s)
                    .await
                    .map_err(kind)?
                    .unwrap();
                assert_eq!(zero.bytes, 0);
                provider
                    .cache
                    .free(&mut provider.channel, &s, key)
                    .await
                    .map_err(kind)?;
                provider.cache.stop(&s).map_err(kind)?;
            }
            acpm.stop(&s).map_err(kind)
        })
        .unwrap_or_else(|| panic!("hung at {k}"));
    if k == u64::MAX {
        result.unwrap();
        let trace = s.records();
        assert_eq!(audit::fences(&trace, MBOX).collect::<Vec<_>>(), []);
        assert_eq!(audit::sync(&trace, MBOX).collect::<Vec<_>>(), []);
    } else {
        match result {
            Ok(()) => assert_eq!(plan.lost_reads(), 0, "lost access at {k}"),
            Err(e) => assert_eq!(e, Kind::Gone, "at {k}"),
        }
    }
    plan.accesses()
}

#[test]
fn acpm_service_and_audit() {
    assert!(integration(u64::MAX) > 30);
}

#[test]
fn acpm_surprise_removal() {
    let count = integration(u64::MAX);
    eprintln!("LWIS cache removal sweep over {count} accesses");
    for k in 0..=count {
        integration(k);
    }
}

proptest! {
    #[test]
    fn smallest_free_partition(busy in any::<u16>(),bytes in 0u64..8192){
        let index=select(&TABLE,busy,bytes);
        let expected=(0..TABLE.len()).find(|i|busy&(1<<i)==0&&bytes>0&&bytes<=u64::from(TABLE[*i].kib)*1024);
        prop_assert_eq!(index,expected);
    }
}

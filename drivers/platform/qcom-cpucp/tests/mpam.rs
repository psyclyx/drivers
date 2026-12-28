//! Memory partitions and their monitors.
mod common;
use common::{cpucp, run, vendor};
use hw::{Bound, Mmio, time::us};
use qcom_cpucp::{
    Error, Fault, Invalid, Unsupported, Wait,
    vendor::mpam::{
        Client, Counts, Gear, LINUX, PARTITIONS, Partition, Usage, Watch, bus_sample, cache_sample,
    },
};
use qcom_cpucp_model::{MONITOR_BYTES, MONITORS, Model, SYSTEM_CACHE};
use sim::Sim;

const CACHE: Client = Client { id: 0, part: 2 };
fn fill(sim: &Sim<Model>, at: usize, words: &[(usize, u32)]) {
    for (o, v) in words {
        sim.mmio().write(hw::Reg::<u32>::new(at + o), *v);
    }
}
#[test]
fn cpu_caches() {
    let sim = cpucp();
    let io = sim.mmio();
    sim.with_device(|d, _| {
        d.answers.insert((PARTITIONS.0, 1), vec![0x1_0002]);
        d.answers.insert((PARTITIONS.0, 2), vec![0xf, 60, 1, 7]);
    });
    let half = Partition {
        capacity: 60,
        portions: 0xf,
        priority: 1,
        slice: 7,
    };
    run(&sim, async {
        let mut vendor = vendor(&io);
        assert_eq!(vendor.mpam_version(&sim).await, Ok(0x1_0002));
        vendor.set_partition(&sim, 1, 17, &half).await.unwrap();
        vendor
            .set_partition(&sim, 1, 17, &half.least())
            .await
            .unwrap();
        assert_eq!(vendor.partition(&sim, 1, 17).await, Ok(half));
        let none = Partition {
            portions: 0,
            ..half
        };
        let r = vendor.set_partition(&sim, 1, 17, &none).await;
        assert_eq!(r, Err(Invalid::Portions.into()));
        vendor
            .watch_partition(&sim, (1, 11), 17, Counts::Capacity, true)
            .await
            .unwrap();
        let r = vendor
            .watch_partition(&sim, (1, 12), 17, Counts::Bandwidth, true)
            .await;
        assert_eq!(r, Err(Invalid::Monitor(12).into()));
        let sent = sim.with_device(|d, _| d.commands.clone());
        let set = |id, words: &[u32]| (0x10, PARTITIONS.0, id, words.to_vec());
        assert_eq!(sent[1], set(1, &[17, 60, 0xf, 1, 6, 0, 1, 7]));
        assert_eq!(sent[2], set(1, &[17, 0, 1, 1, 6, 0, 1, 7]));
        assert_eq!(sent[3], (0x11, PARTITIONS.0, 2, vec![1, 17]));
        assert_eq!(sent[4], set(2, &[1, 17, 11, 2, 1, 0]));

        // The second cache, monitor 11.
        let at = MONITORS + 336;
        fill(
            &sim,
            at,
            &[(0, 4), (4, 1), (72 + 44, 99), (200 + 92, 1), (328, 5)],
        );
        let memory = io.window(MONITORS);
        let s = cache_sample(&sim, &memory, LINUX, 1, 11).await.unwrap();
        assert_eq!((s.time, s.capacity, s.bytes), (5, 99, 1 << 32));
        for (cache, monitor) in [(3, 0), (0, 12)] {
            let r = cache_sample(&sim, &memory, LINUX, cache, monitor).await;
            assert_eq!(r, Err(Invalid::Monitor(monitor).into()));
        }
        let r = cache_sample(&sim, &memory, Bound::new(us(9), us(0)), 1, 1).await;
        assert_eq!(r, Err(Invalid::Timing.into()));
        // The firmware stops in the middle of a change.
        fill(&sim, at, &[(0, 5)]);
        let r = cache_sample(&sim, &memory, LINUX, 1, 11).await;
        let waiting_for = Wait::Counters;
        assert!(matches!(r, Err(Error::Timeout { waiting_for: w, .. }) if w == waiting_for));
    });
}
#[test]
fn bus() {
    let sim = cpucp();
    let io = sim.mmio();
    sim.with_device(|d, _| {
        d.answers.insert((PARTITIONS.0, 3), vec![3]);
    });
    run(&sim, async {
        let mut v = vendor(&io);
        v.set_bus_gear(&sim, (3, 0x100), 4).await.unwrap();
        assert_eq!(v.bus_gear(&sim, (3, 0x100)).await, Ok(3));
        v.watch_bus(&sim, (3, 0x10), true).await.unwrap();
        let sent = sim.with_device(|d, _| d.commands.clone());
        assert_eq!((sent[0].2, &sent[0].3), (4, &vec![3, 0x100, 4, 0, 0]));
        assert_eq!((sent[2].2, &sent[2].3), (5, &vec![3, 0x10, 0, 0, 1, 0]));
        let at = MONITORS + MONITOR_BYTES;
        let m = io.window(at);
        fill(&sim, at + 24, &[(4, 3), (12, 8), (16, 9)]);
        let s = bus_sample(&sim, &m, LINUX, 0x1_0001, 1).await.unwrap();
        assert_eq!((s.time, s.bytes), (9, 8));
        fill(&sim, at + 64, &[(4, 3), (16, 6), (20, 1), (24, 7)]);
        let s = bus_sample(&sim, &m, LINUX, 0x1_0002, 2).await.unwrap();
        assert_eq!((s.time, s.bytes), (7, 6 | 1 << 32));
        let r = bus_sample(&sim, &m, LINUX, 0x1_0002, 32).await;
        assert_eq!(r, Err(Invalid::Monitor(32).into()));
        sim.with_device(|d, _| d.vanish());
        let r = bus_sample(&sim, &m, LINUX, 0x1_0002, 2).await;
        assert_eq!(r, Err(Error::Gone));
    });
}
#[test]
fn system_cache() {
    for version in [None, Some(3), Some(0x1_0000)] {
        let sim = cpucp();
        let io = sim.mmio();
        sim.with_device(|d, _| d.cache_version = version);
        run(&sim, async {
            let mut v = vendor(&io);
            let m = io.window(SYSTEM_CACHE);
            let c = v
                .start_system_cache(&sim, &m, MONITOR_BYTES, 2)
                .await
                .unwrap();
            assert_eq!(c.parts(), 5, "{version:?}");
            let monitors = if version.is_some() {
                [5, 2, 4, 4]
            } else {
                [0; 4]
            };
            assert_eq!(c.monitors, monitors);
            v.set_gear(&sim, CACHE, Gear(2)).await.unwrap();
            assert_eq!(v.gear(&sim, CACHE).await, Ok(Gear(2)));
            v.reset_gear(&sim, CACHE, Gear(2)).await.unwrap();
            assert_eq!(v.gear(&sim, CACHE).await, Ok(Gear(0)));

            let off = c.read(&sim, &m, LINUX, Some(CACHE)).await.unwrap();
            assert_eq!((off.lines, off.misses, off.back), (None, None, None));
            sim.with_device(|d, _| d.cache_count(2, [10, 1 << 33, 30, 40]));
            v.watch(&sim, &c, CACHE, Watch::Lines, true).await.unwrap();
            v.watch(&sim, &c, CACHE, Watch::Misses, true).await.unwrap();
            let r = v.watch(&sim, &c, CACHE, Watch::Front, true).await;
            // Only the newest firmware counts bytes for each partition.
            let newest = version == Some(0x1_0000);
            let none = Err(Unsupported::Monitor(0).into());
            assert_eq!(r, if newest { Ok(()) } else { none });
            let on = c.read(&sim, &m, LINUX, Some(CACHE)).await.unwrap();
            let expected = Usage {
                time: 0,
                lines: Some(10),
                misses: Some(1 << 33),
                front: newest.then_some(30),
                back: None,
            };
            assert_eq!(on, expected);
            v.watch(&sim, &c, CACHE, Watch::Lines, false).await.unwrap();
            let on = c.read(&sim, &m, LINUX, Some(CACHE)).await.unwrap();
            assert_eq!(on.lines, None);

            let sums = v.watch(&sim, &c, CACHE, Watch::TotalBack, true).await;
            let read = c.read(&sim, &m, LINUX, None).await;
            if version.is_some() {
                sums.unwrap();
                let last = if newest { 5 } else { 4 };
                sim.with_device(|d, _| d.cache_count(last, [0, 0, 70, 80]));
                let r = c.read(&sim, &m, LINUX, None).await.unwrap();
                assert_eq!((r.front, r.back), (None, Some(80)));
            } else {
                assert_eq!(sums, none);
                assert_eq!(read, Err(Invalid::Monitor(0).into()));
            }
            let who = Client { id: 9, part: 0 };
            let r = c.read(&sim, &m, LINUX, Some(who)).await;
            assert_eq!(r, Err(Invalid::Monitor(9).into()));
            v.stop_system_cache(&sim).await.unwrap();
            assert_eq!(sim.with_device(|d, _| d.cache_state), 0);
        });
    }
}
#[test]
fn a_system_cache_that_does_not_fit() {
    let sim = cpucp();
    let io = sim.mmio();
    run(&sim, async {
        let mut v = vendor(&io);
        let m = io.window(SYSTEM_CACHE);
        // Six entries of 40 bytes after 24.
        for (bytes, msc) in [(263, 2), (MONITOR_BYTES, 1)] {
            let r = v.start_system_cache(&sim, &m, bytes, msc).await;
            assert_eq!(r, Err(Fault::Reply.into()));
            assert_eq!(sim.with_device(|d, _| d.cache_state), 0);
        }
        let c = v.start_system_cache(&sim, &m, 264, 2).await.unwrap();
        sim.with_device(|d, _| d.cache_monitors = 0b1101);
        let r = v.watch(&sim, &c, CACHE, Watch::Misses, true).await;
        assert_eq!(r, Err(Unsupported::Monitor(0).into()));
        sim.with_device(|d, _| d.cache_version = Some(0x2_0000));
        let r = v.start_system_cache(&sim, &m, 264, 2).await;
        assert_eq!(r, Err(Unsupported::Version(0x2_0000).into()));
        sim.with_device(|d, _| d.vanish());
        let r = c.read(&sim, &m, LINUX, Some(CACHE)).await;
        assert_eq!(r, Err(Error::Gone));
    });
}

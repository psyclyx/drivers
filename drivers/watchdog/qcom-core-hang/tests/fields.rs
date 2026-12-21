//! Compare settings against the Linux masks and an independent word set.
use proptest::prelude::*;
use qcom_core_hang::{Change, Config, Registers, Settings, regs::Control};

proptest! {
    #[test]
    fn update(
        old: u32, t: u32, threshold: Option<u32>,
        enabled: Option<bool>, event: Option<u8>,
    ) {
        let s = Settings::decode(Control(old),t);
        prop_assert_eq!(s.threshold, t);
        prop_assert_eq!(s.event, ((old >> 4) & 15) as u8);
        prop_assert_eq!(s.enabled, old & 2 != 0);
        prop_assert_eq!(s.encode(Control(old)).unwrap().0, old);
        let change = Change { event, threshold, enabled };
        let next = s.changed(change);
        let ok = change != Change::default() && threshold != Some(0)
            && event.is_none_or(|e| e <= 15)
            && (!enabled.unwrap_or(s.enabled) || threshold.unwrap_or(t) != 0);
        prop_assert_eq!(next.is_ok(), ok);
        if let Ok(v) = next {
            let mut expected = old;
            if let Some(arm) = enabled {
                expected = (expected & !2) | u32::from(arm) << 1;
            }
            if let Some(sel) = event {
                expected = (expected & !0xf0) | u32::from(sel) << 4;
            }
            prop_assert_eq!(v.encode(Control(old)).unwrap().0, expected);
            prop_assert_eq!(v.threshold, threshold.unwrap_or(t));
        }
    }

    #[test]
    fn topology(pairs: [Option<(u8, u8)>; 6], misalign: Option<usize>) {
        let mut words = std::collections::BTreeSet::new();
        let mut valid = false;
        let mut cpus = [None; 6];
        for (i, p) in pairs.into_iter().enumerate() {
            if let Some((a,b)) = p {
                valid = true;
                let threshold = u64::from(a) * 4;
                let mut config = u64::from(b) * 4;
                if misalign.is_some_and(|n| n % 6 == i) {
                    config += 1;
                }
                cpus[i] = Some(Registers { threshold, config });
                for word in [config,threshold] {
                    valid &= words.insert(word);
                }
            }
        }
        let cfg = Config { cpus };
        let expected = valid && words.iter().all(|&w| w!=0 && w%4==0)
            && words.len() == cpus.iter().flatten().count()*2;
        prop_assert_eq!(cfg.validate().is_ok(), expected);
    }
}

#[test]
fn reject_collisions() {
    let a = Registers {
        config: 0x20,
        threshold: 0x28,
    };
    for b in [
        a,
        Registers {
            config: a.threshold,
            threshold: 0x100,
        },
        Registers {
            config: 0x24,
            threshold: a.config,
        },
    ] {
        let cfg = Config {
            cpus: [Some(a), None, Some(b)],
        };
        assert!(cfg.validate().is_err());
    }
    assert!(Config::<0> { cpus: [] }.validate().is_err());
}

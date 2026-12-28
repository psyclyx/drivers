//! Board programs and the requester hash against simpler oracles.
use proptest::{collection::hash_set, prelude::*};
use qcom_pcie::{
    PhySequence, Sequencer, StreamEntry,
    wire::{STREAMS, StreamTable, hash},
};

/// `crc8_populate_msb` and `crc8()` of the kernel.
fn crc8(bytes: [u8; 2]) -> u8 {
    let mut table = [0u8; 256];
    let mut t = 0x80u8;
    let mut i = 1;
    while i < 256 {
        t = (t << 1) ^ if t & 0x80 != 0 { 7 } else { 0 };
        for j in 0..i {
            table[i + j] = table[j] ^ t;
        }
        i *= 2;
    }
    bytes.iter().fold(0, |c, b| table[usize::from(c ^ b)])
}
proptest! {
    #[test]
    fn hash_is_the_kernel_crc(id in any::<u16>()) {
        prop_assert_eq!(hash(id), crc8(id.to_be_bytes()));
    }
    #[test]
    fn every_requester_finds_its_stream(ids in hash_set(any::<u16>(), 0..=STREAMS), other in any::<u16>()) {
        let entries: Vec<_> = ids
            .iter()
            .enumerate()
            .map(|(i, &requester)| StreamEntry { requester, sid: i as u8 })
            .collect();
        match StreamTable::new(&entries) {
            Ok(table) => {
                for e in &entries {
                    prop_assert_eq!(table.lookup(e.requester), Some(e.sid));
                }
                if !ids.contains(&other) {
                    prop_assert_eq!(table.lookup(other), None);
                }
                let mut slots: Vec<_> = table.iter().map(|s| s.0).collect();
                slots.sort_unstable();
                slots.dedup();
                prop_assert_eq!(slots.len(), entries.len());
            }
            // Only a chain that reaches the last slot is refused.
            Err(_) => prop_assert!(ids.iter().any(|&i| hash(i) >= 240)),
        }
    }
    #[test]
    fn sequences_keep_every_write(words in proptest::collection::vec((0u32..0x800, any::<u32>(), 0u32..50), 1..60)) {
        let flat: Vec<_> = words.iter().flat_map(|w| [w.0 * 4, w.1, w.2]).collect();
        let got: Vec<_> = PhySequence::new(&flat).unwrap().iter()
            .map(|w| (u32::from(w.offset) / 4, w.value, w.delay_us)).collect();
        prop_assert_eq!(got, words);
    }
    #[test]
    fn manager_words_never_touch_the_start_register(program in 1usize..1200, branch in 0usize..64, first in any::<u16>(), start in any::<u16>()) {
        let (a, b) = (vec![1; program], vec![2; branch]);
        if let Ok(s) = Sequencer::new(&a, &b, first, start) {
            let mut seen = std::collections::BTreeSet::new();
            for (at, _) in s.words() {
                prop_assert!(at % 4 == 0 && at < s.start() && seen.insert(at));
            }
            prop_assert_eq!(seen.len(), program + branch);
        }
    }
}

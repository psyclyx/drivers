//! QSEE kernel policy and reference proofs.
#[kani::proof]
fn approved_descriptor_does_not_alias_workspace() {
    let image = crate::SignedImage {
        region: scm::memory::Region {
            base: kani::any(),
            size: kani::any(),
        },
        metadata: kani::any(),
    };
    let workspace = scm::memory::Region {
        base: kani::any(),
        size: kani::any(),
    };
    if image.valid(workspace) {
        assert!(image.metadata > 0);
        assert!(image.metadata < (image.region.size as u32));
        let end = image.region.base + image.region.size;
        assert!(end <= workspace.base || workspace.base + workspace.size <= image.region.base);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn listener_ranges_follow_command_and_empty_grant_tables() {
    use crate::{Config, Server};
    let size: u64 = kani::any();
    let region = scm::memory::Region { base: 64, size };
    let mut slots = [Server::new(11, kani::any()), Server::new(12, kani::any())];
    if let Ok(n) = Config::kernel(4).validate(&[], &mut slots, region) {
        assert!(n >= 64 && n % 64 == 0);
        assert_eq!(n + 128, slots[0].offset);
        assert_eq!(slots[0].offset + slots[0].bytes, slots[1].offset);
        assert_eq!(u64::from(slots[1].offset + slots[1].bytes), size);
        assert!(slots[0].offset < slots[1].offset && u64::from(slots[1].offset) < size);
    }
}
#[kani::proof]
#[kani::unwind(9)]
fn grant_table_adds_only_the_expected_two_arguments() {
    use hw::BusAddr;
    use qtee::app::{Format, Layout};
    let id: u32 = kani::any();
    let input = BusAddr(kani::any());
    let output = BusAddr(kani::any());
    let table = BusAddr(kani::any());
    let layout = Layout::plan(Format::Padded, 6, 9).unwrap();
    let basic = crate::monitor::send(id, input, output, layout, None);
    let extended = crate::monitor::send(id, input, output, layout, Some(table));
    assert_eq!(basic.arginfo(), 0x885);
    assert_eq!(extended.arginfo(), 0x8887);
    let expected = [u64::from(id), input.0, 64, output.0, 64];
    for (i, &word) in expected.iter().enumerate() {
        assert_eq!(basic.words()[i], word);
        assert_eq!(extended.words()[i], word);
    }
    assert_eq!(extended.words()[5], table.0);
    assert_eq!(extended.words()[6], 32);
}

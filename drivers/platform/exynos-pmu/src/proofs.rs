use crate::{Gate, wire};
#[kani::proof]
fn wake() {
    let line: u8 = kani::any();
    if let Some((word, bit)) = wire::wake(line) {
        assert!(word < 3 && bit.is_power_of_two());
        assert_eq!(word * 32 + bit.trailing_zeros() as usize, line as usize);
    } else {
        assert!(line >= 96);
    }
}
#[kani::proof]
fn requests() {
    let gate = match kani::any::<u8>() & 7 {
        0 => Gate::Nfc,
        1 => Gate::Usb2,
        2 => Gate::Usb3,
        3 => Gate::Display,
        4 => Gate::Camera,
        5 => Gate::Ufs,
        6 => Gate::Pcie0,
        _ => Gate::Pcie1,
    };
    let enable: bool = kani::any();
    let [fid, addr, mode, mask, value] = gate.request(enable).args();
    assert_eq!(fid, 0x8200_0504);
    assert_eq!(addr & 0xffff_0000, wire::BASE);
    assert_eq!(addr & 0x3fff, gate.field().0.offset as u32);
    if mode == 1 {
        assert_eq!(addr & 0xc000, if enable { 0xc000 } else { 0x8000 });
        assert!(mask < 32);
    } else {
        assert_eq!(mode, 2);
        assert!(mask.is_power_of_two());
        assert_eq!(value, if enable { mask } else { 0 });
    }
}

#[kani::proof]
fn protected_span() {
    let pa: u64 = kani::any();
    let n: usize = kani::any();
    let base = crate::protected::base(pa, n);
    let end = u128::from(pa) + n as u128;
    assert_eq!(
        base.is_some(),
        n != 0 && pa % 4 == 0 && n % 4 == 0 && end <= 1u128 << 32
    );
}
#[kani::proof]
fn register_lanes() {
    let addr: u32 = kani::any();
    let value: u32 = kani::any();
    let width: usize = 1 << kani::any::<u8>().min(2);
    kani::assume(addr as usize % width == 0);
    let [id, word, op, first, second] = crate::protected::command(addr, width, value).args();
    assert_eq!(id, wire::SMC_CMD_PRIV_REG);
    assert_eq!(word, addr & !3);
    if width == 4 {
        assert_eq!(op, 1);
        assert_eq!(first, value);
        assert_eq!(second, 0);
    } else {
        let lane = (addr % 4) * 8;
        assert_eq!(op, 2);
        assert_eq!(first.count_ones(), width as u32 * 8);
        assert_eq!(first.trailing_zeros(), lane);
        assert_eq!(second & !first, 0);
        assert_eq!(second >> lane, value & if width == 1 { 255 } else { 65535 });
    }
}

#[kani::proof]
fn boot_words() {
    use crate::restart::{BootMode, Mirror};
    let n: u32 = kani::any();
    if let Some(v) = BootMode::from_tagged(n) {
        assert_eq!(n, v.tagged());
        assert_eq!(BootMode::decode(n & 0x7fff_ffff), Some(v));
    }
    if let Some(v) = BootMode::decode(n) {
        assert_eq!(v as u32, n);
        assert_eq!(BootMode::from_tagged(v.tagged()), Some(v));
        assert_eq!(BootMode::from_tagged(n), None);
    }
    assert_eq!(Mirror::new(n).is_some(), n.checked_add(3).is_some());
}

#[kani::proof]
fn system_wake() {
    let words: [u32; 2] = kani::any();
    let status = crate::WakeStatus(words);
    let [a, b] = status.system();
    assert_eq!(a | (words[0] & 48), words[0]);
    assert_eq!(b | (words[1] & 0x4_0000), words[1]);
    assert_eq!(status.external(), a != words[0]);
    assert_eq!(status.rtc(), a & 1 != 0);
    assert_eq!(status.aoca3(), b & 32 != 0);
    assert_eq!(status.aocf1(), b & 64 != 0);
    assert_eq!(b & 0x4_0000, 0);
}

//! SDAM pages of PMK8850 with the parts of the PMIC firmware that fill
//! them.
#![forbid(unsafe_code)]
use hw::Kind;
use qcom_pmic_telemetry::{panel::FIRST, power::Pages};
use spmi::{Data, Peripheral};
use spmi_model::{Page, Target, TargetBus};

/// Rail power pages of the OnePlus 15.
pub const POWER: Pages = Pages {
    config: Peripheral::new(0, 0xa0).unwrap(),
    fraction: Peripheral::new(0, 0xa1).unwrap(),
    data: Peripheral::new(0, 0xa2).unwrap(),
};
/// Panel current pages.
pub const PANEL: [Peripheral; 3] = [
    Peripheral::new(0, 0xaa).unwrap(),
    Peripheral::new(0, 0xab).unwrap(),
    Peripheral::new(0, 0xac).unwrap(),
];
/// Panel supply of PMD802x, on the second bus.
pub const SUPPLY: Peripheral = Peripheral::new(4, 0xf9).unwrap();
/// Battery temperature page.
pub const BATTERY: Peripheral = Peripheral::new(0, 0xb7).unwrap();

/// One page of shared memory.
#[derive(Default)]
pub struct Sdam {
    /// Contents with fault injection.
    pub page: Page,
    /// Software triggers not yet seen by the firmware.
    pub triggers: u32,
    /// The first panel page, which has a clear register.
    clears: bool,
    /// Reads until the firmware restarts the power record.
    pub restarts: u32,
}
impl Target for Sdam {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        let count = offset == 0x47 && matches!(data, Data::Read(_));
        if self.page.access(offset, data)? {
            if offset == 0xe5 {
                self.triggers += 1;
            }
            if offset == 0x51 && self.clears {
                self.page[0x50] &= !self.page[0x51];
                self.page[0x51] = 0;
            }
        } else if count && self.restarts > 0 {
            self.restarts -= 1;
            self.page[0x47] = self.page[0x47].wrapping_sub(1);
        }
        Ok(())
    }
}
/// The memory page behind a peripheral.
pub fn sdam(b: &mut TargetBus, page: Peripheral) -> &mut Sdam {
    b.target(page).unwrap()
}
/// First bus. Rail 0 is SID 1 page 0x9b and rail 2 is SID 3 page 0xa4, in
/// 1 ms periods with 400 uW per code.
pub fn bus() -> TargetBus {
    let mut b = TargetBus::default();
    for page in [
        POWER.config,
        POWER.fraction,
        POWER.data,
        BATTERY,
        OVERCURRENT,
        ALARM,
        CLEAR,
    ] {
        b.attach(page, Sdam::default());
    }
    for page in PANEL {
        let clears = page == PANEL[0];
        b.attach(
            page,
            Sdam {
                clears,
                ..Sdam::default()
            },
        );
    }
    let config = &mut sdam(&mut b, POWER.config).page;
    let head = [200, 4, 2, 0, 32, 0, 0, 0];
    let rails = [0x81, 0x9b, 8, 0x82, 0x9b, 0, 0x83, 0xa4, 8];
    for (offset, value) in (0x45..).zip(head.into_iter().chain(rails)) {
        config[offset] = value;
    }
    let battery = &mut sdam(&mut b, BATTERY).page;
    battery[0x49] = 0x12;
    battery[0x4b] = 10;
    b
}
/// Second bus with the panel supply.
pub fn supply() -> TargetBus {
    let mut page = Page::default();
    page[5] = 7;
    TargetBus::default().with(SUPPLY, page)
}
/// Let the power firmware run: it acts on triggers, then adds the codes of
/// the first rails.
pub fn measure(b: &mut TargetBus, elapsed_ms: u32, codes: &[u64]) {
    let fraction = sdam(b, POWER.fraction);
    let acknowledged = fraction.triggers != 0;
    fraction.triggers = 0;
    let data = &mut sdam(b, POWER.data).page;
    if acknowledged {
        for offset in 0x4d..0xc0 {
            data[offset] = 0;
        }
    }
    if data[0x45] != 0x80 {
        return;
    }
    let mut clock = u32::from_le_bytes([data[0x49], data[0x4a], data[0x4b], data[0x4c]]);
    clock = clock.wrapping_add(elapsed_ms);
    for (offset, byte) in (0x49..).zip(clock.to_le_bytes()) {
        data[offset] = byte;
    }
    data[0x47] = data[0x47].saturating_add(1);
    for (first, code) in (0x4d..).step_by(5).zip(codes) {
        let mut sum = [0; 8];
        for (offset, byte) in (first..).zip(&mut sum[..5]) {
            *byte = data[offset];
        }
        let sum = (u64::from_le_bytes(sum) + code).to_le_bytes();
        for (offset, byte) in (first..).zip(&sum[..5]) {
            data[offset] = *byte;
        }
    }
}
/// Let the panel firmware fill part of a page and raise its status. False
/// when sampling is off.
pub fn sample(b: &mut TargetBus, index: usize, codes: &[u8]) -> bool {
    let control = &mut sdam(b, PANEL[0]).page;
    if control[0x60] & (1 << index) == 0 || codes.is_empty() {
        return false;
    }
    control[[0x52, 0x53, 0x61][index]] = FIRST[index] + codes.len() as u8 - 1;
    control[0x50] |= 8 << index;
    let page = &mut sdam(b, PANEL[index]).page;
    for (offset, &code) in (FIRST[index]..).zip(codes) {
        page[offset] = code;
    }
    true
}
/// Let the battery firmware log one code.
pub fn log(b: &mut TargetBus, code: u16) {
    let page = &mut sdam(b, BATTERY).page;
    if page[0x4a] != 1 {
        return;
    }
    let word = |page: &Page, r: u8| u16::from_le_bytes([page[r], page[r + 1]]);
    let range = (0..7)
        .take_while(|i| code > word(page, 0x4c + 2 * i))
        .count() as u8;
    page[0x60 + 4 * range] += 1;
    let [low, high] = code.to_le_bytes();
    if code > word(page, 0x5c) {
        page[0x5c] = low;
        page[0x5d] = high;
    }
    if code < word(page, 0x5e) {
        page[0x5e] = low;
        page[0x5f] = high;
    }
}
/// Page with the overcurrent events.
pub const OVERCURRENT: Peripheral = Peripheral::new(0, 0x70).unwrap();
/// Page with the alarm events.
pub const ALARM: Peripheral = Peripheral::new(0, 0x71).unwrap();
/// Page whose trigger clears the overcurrent events.
pub const CLEAR: Peripheral = Peripheral::new(0, 0x82).unwrap();
/// Let the firmware record an event of a rail, as the latest of three.
pub fn trip(b: &mut TargetBus, log: Peripheral, rail: Peripheral, mode: u8) {
    let page = &mut sdam(b, log).page;
    for offset in (0x78..0x7c).rev() {
        page[offset] = page[offset - 2];
    }
    page[0x76] = rail.sid() << 4 | mode;
    page[0x77] = rail.page();
}
/// Let the firmware act on the trigger. The sources only say that it clears
/// the overcurrent events.
pub fn forget(b: &mut TargetBus) {
    if core::mem::take(&mut sdam(b, CLEAR).triggers) != 0 {
        let page = &mut sdam(b, OVERCURRENT).page;
        for offset in 0x76..0x7c {
            page[offset] = 0;
        }
    }
}

//! Register page of a PMIC eUSB2 repeater.
#![forbid(unsafe_code)]
use hw::Kind;
use qcom_eusb2_repeater::{Config, Timeouts, Tune};
use spmi::{Data, Peripheral};
use spmi_model::{Page, Target, TargetBus};

/// eusb2-repeater@fd00 of PMIH010x on the second bus of the OnePlus 15.
pub const PAGE: Peripheral = Peripheral::new(7, 0xfd).unwrap();
/// `qcom,param-override-seq` of that node.
pub const DEVICE_CELLS: [[u32; 2]; 5] = [[0x0e, 0x51], [7, 0x53], [4, 0x54], [2, 0x55], [4, 0x57]];
/// `qcom,host-param-override-seq` of that node.
pub const HOST_CELLS: [[u32; 2]; 5] = [[0x0e, 0x51], [7, 0x53], [5, 0x54], [3, 0x55], [5, 0x57]];

/// Decode a property.
pub fn tunes(cells: [[u32; 2]; 5]) -> [Tune; 5] {
    cells.map(|c| Tune::from_cells(c).unwrap())
}
/// The phone's configuration.
pub const fn config<'a>(device: &'a [Tune], host: &'a [Tune]) -> Config<'a> {
    Config {
        page: PAGE,
        device,
        host,
        timeouts: Timeouts::LINUX,
    }
}
/// Repeater registers. The status follows the enable bit.
#[derive(Default)]
pub struct Repeater {
    /// Register file with fault injection.
    pub page: Page,
    /// Status reads before OK. `None` never reports it.
    pub polls: Option<u8>,
}
impl Repeater {
    /// Revision 3, ready after one look.
    pub fn new() -> Self {
        let mut page = Page::default();
        page[0] = 3;
        // Bits outside the fields must survive.
        page[0x46] = 1;
        page[0xe8] = 2;
        page[0xed] = 4;
        Self {
            page,
            polls: Some(1),
        }
    }
}
impl Target for Repeater {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        if offset == 8 && matches!(data, Data::Read(_)) {
            let on = self.page[0x46] & 0x80 != 0;
            self.page[8] = match &mut self.polls {
                Some(0) if on => 0x80,
                Some(n) if on => {
                    *n -= 1;
                    0
                }
                _ => 0,
            };
        }
        self.page.transfer(offset, data)
    }
}
/// A bus with this repeater.
pub fn bus() -> TargetBus {
    TargetBus::default().with(PAGE, Repeater::new())
}

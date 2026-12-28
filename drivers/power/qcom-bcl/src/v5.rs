//! BCL digital revision 5 of the SM8850 PMICs: writable voltage trips,
//! wider ADC words and a peak monitor.
//! linux: drivers/thermal/qcom/qti_bcl_pmic5.c.
use crate::{
    CurrentTrip, Fault, Invalid, Reading, Result, Unsupported,
    error::bus,
    regs::{BCL_IBAT_HIGH, BCL_IBAT_READ, BCL_IRQ_STATUS, BCL_MONITOR_EN, BCL_VBAT_READ, MONITOR},
};
use hw::{Diag, Sleep, lifecycle::enter};
use spmi::{Peripheral, Spmi};

const REVISION1: u8 = 0;
const PARAM_1: u8 = 0x0e;
const HAS_ADC: u8 = 1;
const HAS_IBAT_ADC: u8 = 4;
const IBAT_TOO_HIGH: u8 = 0x4c;
const IBAT_TOO_HIGH_REV4: u8 = 0x4d;
const BPM_EN: u8 = 0xa0;
const BPM_DATA: u8 = 0xa2;
const BPM_RUN: u8 = 0x80;
const BPM_HOLD: u8 = 0x81;

/// One row of `bcl_match`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Chip {
    /// Registers of the three voltage trips, first the highest voltage.
    registers: [u8; 3],
    /// The first trip compares the ADC, the others are comparators.
    adc_trip: bool,
    /// The ADC registers have one byte.
    byte: bool,
    /// Accepted trips in millivolts.
    range: (u32, u32),
}
impl Chip {
    /// `qcom,bcl-v5`, the battery voltage.
    pub const PMIH010X: Self = Self {
        registers: [0x48, 0x49, 0x4a],
        adc_trip: true,
        byte: false,
        range: (2250, 3600),
    };
    /// `qcom,pmh0101-bcl-v5`, the phone supply.
    pub const PMH0101: Self = Self {
        registers: [0x47, 0x49, 0x4a],
        adc_trip: false,
        byte: true,
        range: (1500, 4000),
    };
    /// Register code of a voltage trip, 0 for the highest.
    /// linux: bcl_set_adc_value, convert_vbat_to_vcmp_val,
    /// convert_vbat_thresh_val_to_adc with `qcom,pmic7-threshold`.
    pub fn encode(self, trip: usize, mv: u32) -> Result<u8> {
        if trip > 2 || mv < self.range.0 || mv > self.range.1 {
            return Err(Invalid::Voltage(mv).into());
        }
        Ok(if trip == 0 && self.adc_trip {
            (mv * 1000 / 49_827) as u8
        } else {
            ((mv - self.range.0) / 25) as u8
        })
    }
    /// Millivolts of an ADC word, `None` while there is no reading.
    /// linux: bcl_read_vbat_tz.
    #[must_use]
    pub fn voltage(self, code: u16) -> Option<u32> {
        if self.byte {
            (code != 127).then(|| u32::from(code) * 49_827 / 1000)
        } else {
            (code != 0x7fff).then(|| (u64::from(code) * 194_637 / 1_000_000) as u32)
        }
    }
}
/// Comparator code of a discharge current. One step is 156.255 mA.
/// linux: bcl_set_ibat with `qcom,pmic7-threshold` and no range cell.
pub fn current_code(ma: u32) -> Result<u8> {
    u8::try_from(u64::from(ma) * 1000 / 156_255).map_err(|_| Invalid::Current(ma).into())
}
/// Voltage trips by battery temperature.
/// linux: bcl_parse_vbat_table, bcl_vbat_range_index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Table<'a>(&'a [(i32, [u32; 3])]);
impl<'a> Table<'a> {
    /// Rows of an upper temperature in tenths of a degree and three trips
    /// in millivolts. The last row also covers all higher temperatures.
    pub fn new(chip: Chip, rows: &'a [(i32, [u32; 3])]) -> Result<Self> {
        if rows.is_empty() || rows.windows(2).any(|w| w[0].0 >= w[1].0) {
            return Err(Invalid::Order.into());
        }
        for (_, trips) in rows {
            for (i, &mv) in trips.iter().enumerate() {
                chip.encode(i, mv)?;
            }
        }
        Ok(Self(rows))
    }
    /// Trips at a temperature in tenths of a degree.
    #[must_use]
    pub fn select(self, temperature: i32) -> [u32; 3] {
        let i = self.0.partition_point(|row| row.0 < temperature);
        self.0[i.min(self.0.len() - 1)].1
    }
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// No transfers.
    Attached,
    /// Monitoring.
    Running,
    /// Handed back.
    Stopped,
    /// Call `stop`, or retry the failed update.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Running => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}
/// Firmware settings found by `start`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detected {
    /// REVISION2 and REVISION1.
    pub revision: (u8, u8),
    /// The supply voltage has an ADC.
    pub voltage: bool,
    /// Register of the severe current trip.
    severe: u8,
    monitor: u8,
    trips: [u8; 3],
    currents: [u8; 2],
}
/// Peaks since the last collection, as raw signed ADC words, and level
/// counts. linux: struct bcl_bpm_stats.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Peaks {
    /// Highest discharge current.
    pub max_current: i16,
    /// Voltage at that moment.
    pub voltage_at_max: i16,
    /// Lowest voltage.
    pub min_voltage: i16,
    /// Current at that moment.
    pub current_at_min: i16,
    /// Entries into levels 0 to 2.
    pub counts: [u8; 3],
}
/// Status and readings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Active level bitmap.
    pub levels: u8,
    /// Supply voltage in millivolts.
    pub voltage_mv: Reading<u32>,
    /// Raw signed current word, positive on discharge.
    pub current: Reading<i16>,
}
/// One BCL page of revision 5.
pub struct Monitor {
    page: Peripheral,
    chip: Chip,
    state: State,
    boot: Option<Detected>,
    voltage: Option<u32>,
    current: Option<i16>,
}
impl Monitor {
    /// Attach a page.
    #[must_use]
    pub const fn new(page: Peripheral, chip: Chip) -> Self {
        Self {
            page,
            chip,
            state: State::Attached,
            boot: None,
            voltage: None,
            current: None,
        }
    }
    /// Current lifecycle.
    #[must_use]
    pub const fn state(&self) -> State {
        self.state
    }
    fn active(&self) -> Result<Detected> {
        Ok(self.boot.ok_or(Invalid::State)?)
    }
    async fn store<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        register: u8,
        value: u8,
    ) -> Result<()> {
        self.page
            .write(b, h, register, &[value])
            .await
            .map_err(bus)?;
        let got = self.page.byte(b, h, register).await.map_err(bus)?;
        if got == value {
            Ok(())
        } else if register == BCL_MONITOR_EN {
            Err(Fault::Enable(got).into())
        } else {
            Err(Fault::Threshold.into())
        }
    }
    fn finish<T>(&mut self, h: &(impl Diag + ?Sized), result: Result<T>, next: State) -> Result<T> {
        let next = if result.is_ok() { next } else { State::Failed };
        enter(h, &mut self.state, next);
        result
    }
    /// Save the firmware settings and enable monitoring and peak capture.
    /// linux: bcl_version_init_and_check, bcl_configure_bcl_peripheral,
    /// bcl_probe.
    pub async fn start<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Detected> {
        if self.boot.is_some() {
            return Err(Invalid::State.into());
        }
        let page = self.page;
        let mut rev = [0; 2];
        page.read(b, h, REVISION1, &mut rev).await.map_err(bus)?;
        let [minor, major] = rev;
        if major < 5 {
            return Err(Unsupported::Revision(major).into());
        }
        let param = page.byte(b, h, PARAM_1).await.map_err(bus)?;
        let severe = if param & HAS_IBAT_ADC != 0 {
            IBAT_TOO_HIGH_REV4
        } else {
            IBAT_TOO_HIGH
        };
        let mut found = Detected {
            revision: (major, minor),
            voltage: param & HAS_ADC != 0,
            severe,
            monitor: page.byte(b, h, BCL_MONITOR_EN).await.map_err(bus)?,
            trips: [0; 3],
            currents: [0; 2],
        };
        for (value, register) in found.trips.iter_mut().zip(self.chip.registers) {
            *value = page.byte(b, h, register).await.map_err(bus)?;
        }
        for (value, register) in found.currents.iter_mut().zip([BCL_IBAT_HIGH, severe]) {
            *value = page.byte(b, h, register).await.map_err(bus)?;
        }
        self.boot = Some(found);
        self.voltage = None;
        self.current = None;
        let result = async {
            self.store(b, h, BCL_MONITOR_EN, MONITOR).await?;
            page.write(b, h, BPM_EN, &[BPM_RUN]).await.map_err(bus)
        }
        .await;
        self.finish(h, result, State::Running).map(|()| found)
    }
    /// Set the three voltage trips, for example from [`Table::select`].
    /// Repeat the call after an error. Linux applies the trips of the
    /// battery PMIC to PMH0101 unless that has a table of its own, as it
    /// has on the OnePlus 15. linux: bcl_dynamic_vbat_work.
    pub async fn set_voltages<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        trips: [u32; 3],
    ) -> Result<()> {
        self.active()?;
        let mut codes = [0; 3];
        for (i, code) in codes.iter_mut().enumerate() {
            *code = self.chip.encode(i, trips[i])?;
        }
        let result = async {
            for (register, code) in self.chip.registers.into_iter().zip(codes) {
                self.store(b, h, register, code).await?;
            }
            Ok(())
        }
        .await;
        self.finish(h, result, State::Running)
    }
    /// Set one discharge current trip. Keep its interrupt masked.
    /// linux: bcl_set_ibat.
    pub async fn set_current<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        which: CurrentTrip,
        ma: u32,
    ) -> Result<()> {
        let boot = self.active()?;
        let code = current_code(ma)?;
        let register = match which {
            CurrentTrip::High => BCL_IBAT_HIGH,
            CurrentTrip::Severe => boot.severe,
        };
        let result = self.store(b, h, register, code).await;
        self.finish(h, result, State::Running)
    }
    async fn word<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        register: u8,
    ) -> Result<[u8; 2]> {
        let mut raw = [0; 2];
        let width = if self.chip.byte { 1 } else { 2 };
        self.page
            .read(b, h, register, &mut raw[..width])
            .await
            .map_err(bus)?;
        Ok(raw)
    }
    /// Read the levels, the voltage if there is an ADC and the current.
    /// linux: bcl_handle_irq, bcl_read_lbat, bcl_read_ibat.
    pub async fn sample<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Sample> {
        let boot = self.active()?;
        let levels = self.page.byte(b, h, BCL_IRQ_STATUS).await.map_err(bus)? & 7;
        let raw = self.word(b, h, BCL_IBAT_READ).await?;
        let raw = if self.chip.byte {
            i16::from(raw[0].cast_signed())
        } else {
            i16::from_le_bytes(raw)
        };
        // Consecutive reads can return zero.
        let current = Reading::select((raw != 0).then_some(raw), self.current);
        let voltage_mv = if boot.voltage {
            let raw = self.word(b, h, BCL_VBAT_READ).await?;
            Reading::select(self.chip.voltage(u16::from_le_bytes(raw)), self.voltage)
        } else {
            Reading::Unavailable
        };
        self.current = current.value();
        self.voltage = voltage_mv.value();
        Ok(Sample {
            levels,
            voltage_mv,
            current,
        })
    }
    /// Freeze, read and restart the peak capture. If a call is dropped in
    /// between, the next one restarts it. linux: get_bpm_stats.
    pub async fn peaks<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<Peaks> {
        self.active()?;
        let page = self.page;
        page.write(b, h, BPM_EN, &[BPM_HOLD]).await.map_err(bus)?;
        let mut words = [0; 8];
        let mut counts = [0; 3];
        page.read(b, h, BPM_DATA, &mut words).await.map_err(bus)?;
        page.read(b, h, BPM_DATA + 8, &mut counts)
            .await
            .map_err(bus)?;
        page.write(b, h, BPM_EN, &[BPM_RUN]).await.map_err(bus)?;
        let word = |i: usize| i16::from_le_bytes([words[2 * i], words[2 * i + 1]]);
        Ok(Peaks {
            max_current: word(0),
            voltage_at_max: word(1),
            min_voltage: word(2),
            current_at_min: word(3),
            counts,
        })
    }
    /// Return the firmware trips and monitor enable. Repeat after an error.
    pub async fn stop<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
    ) -> Result<()> {
        let boot = self.active()?;
        let result = async {
            for (register, code) in self.chip.registers.into_iter().zip(boot.trips) {
                self.store(b, h, register, code).await?;
            }
            for (register, code) in [BCL_IBAT_HIGH, boot.severe].into_iter().zip(boot.currents) {
                self.store(b, h, register, code).await?;
            }
            self.store(b, h, BCL_MONITOR_EN, boot.monitor).await
        }
        .await;
        self.finish(h, result, State::Stopped)?;
        self.boot = None;
        Ok(())
    }
}

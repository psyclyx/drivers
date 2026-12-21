//! Device-management simulator retaining no identifiers.
use crate::{Engine, Events};
use qmi::{
    Message, ServiceResult,
    dms::modem as m,
    radio::{Empty, Octets},
};
/// Synthetic device information and power state.
#[derive(Default)]
pub struct Management {
    /// Event reporting preferences.
    pub report: m::Selection,
    /// Current operating mode.
    pub mode: u8,
    /// Card status.
    pub card: u8,
    /// User time.
    pub clock: u64,
}
impl Engine for Management {
    type Client = qcom_modem::Management;
    fn respond(
        &mut self,
        msg: Message<'_>,
        dst: &mut [u8],
        events: &mut Events,
    ) -> ServiceResult<usize> {
        exchange!(msg, dst; supported m::GetSupported;
            m::Reset => |_| {
                self.report = m::Selection::default();
                Empty
            },
            m::Configure => |v| {
                self.report = v;
                Empty
            },
            m::GetCapabilities => |_| m::Capabilities {
                limits: m::Limits {
                    tx: 1000,
                    rx: 2000,
                    service: 3,
                    sim: 1,
                    interfaces: Octets(&[8, 12]),
                },
            },
            m::GetManufacturer => |_| m::Text {
                value: b"simulated",
            },
            m::GetModel => |_| m::Text { value: b"QMI" },
            m::GetHardware => |_| m::Text { value: b"mock" },
            m::GetRevision => |_| m::Text { value: b"v1" },
            m::GetSoftware => |_| m::Text { value: b"model" },
            m::GetNumber => |_| m::Text { value: b"synthetic-number" },
            m::GetIccid => |_| m::Text { value: b"synthetic-card" },
            m::GetImsi => |_| m::Text { value: b"synthetic-subscriber" },
            m::GetIds => |_| m::Identifiers::default(),
            m::GetPower => |_| m::Supply {
                power: m::Power {
                    flags: 2,
                    level: 50,
                },
            },
            m::GetMode => |_| m::Operating {
                mode: self.mode,
                offline: None,
                restricted: None,
            },
            m::SetMode => |v| {
                self.mode = v.mode;
                if self.report.mode == Some(true) {
                    events.post(
                        m::Changed,
                        m::Report {
                            mode: Some(v.mode),
                            ..Default::default()
                        },
                    )?;
                }
                Empty
            },
            m::GetTime => |_| m::Time {
                device: m::DeviceTime {
                    ticks: [1, 2, 3, 4, 5, 6],
                    source: 1,
                },
                system: None,
                user: Some(self.clock),
            },
            m::SetTime => |v| {
                self.clock = v.value;
                Empty
            },
            m::GetPrl => |_| m::Prl {
                version: 1,
                exclusive: None,
            },
            m::GetActivation => |_| m::Provisioning { state: 1 },
            m::GetCard => |_| m::Card { state: self.card },
            m::GetBands => |_| m::Bands {
                legacy: 1,
                lte: Some(3),
                extended: None,
                nr: None,
            },
        )
    }
}

//! RA9530 registers. linux: p9221_charger.h and p9221_chip.c.
//! Addresses are sent high byte first. Multibyte values are little-endian.
/// Product ID.
pub const CHIP_ID: u16 = 0x00;
/// Chip revision.
pub const CHIP_REVISION: u16 = 0x02;
/// OTP major version.
pub const OTP_FW_MAJOR_REV: u16 = 0x04;
/// OTP minor version.
pub const OTP_FW_MINOR_REV: u16 = 0x06;
/// SRAM major version.
pub const SRAM_FW_MAJOR_REV: u16 = 0x1c;
/// SRAM minor version.
pub const SRAM_FW_MINOR_REV: u16 = 0x1e;
/// Live status.
pub const STATUS: u16 = 0x34;
/// Latched events.
pub const INT: u16 = 0x36;
/// Interrupt sources.
pub const INT_ENABLE: u16 = 0x38;
/// W1C operand.
pub const INT_CLEAR: u16 = 0x3a;
/// Charge state packet operand.
pub const CHARGE_STAT: u16 = 0x3e;
/// End-of-power reason.
pub const EPT: u16 = 0x3f;
/// Rectified voltage in millivolts.
pub const VRECT: u16 = 0x40;
/// Output voltage in millivolts.
pub const VOUT: u16 = 0x42;
/// Output current in milliamps.
pub const IOUT: u16 = 0x44;
/// Die temperature in Celsius.
pub const DIE_TEMP: u16 = 0x46;
/// Operating frequency in kHz.
pub const OP_FREQ: u16 = 0x48;
/// WPC operating mode.
pub const SYSTEM_MODE: u16 = 0x4c;
/// Transmit mode control.
pub const TX_CMD: u16 = 0x4d;
/// Command port.
pub const COM: u16 = 0x4e;
/// Proprietary packet out.
pub const PP_SEND: u16 = 0x50;
/// Transmitter current limit.
pub const TX_I_API_LIM: u16 = 0x56;
/// Proprietary packet in.
pub const PP_RECV: u16 = 0x58;
/// Ping frequency.
pub const TX_PINGFREQ: u16 = 0x6a;
/// Output voltage in 10 mV.
pub const VOUT_SET: u16 = 0x6c;
/// Receiver foreign-object coefficients.
pub const FOD: u16 = 0x70;
/// Transmit current hysteresis.
pub const I_API_HYS: u16 = 0x82;
/// Receiver Q factor.
pub const EPP_Q_FACTOR: u16 = 0x83;
/// Guaranteed power.
pub const EPP_TX_GUARANTEED_POWER: u16 = 0x84;
/// Potential power.
pub const EPP_TX_POTENTIAL_POWER: u16 = 0x85;
/// Transmitter capabilities.
pub const EPP_TX_CAPABILITY_FLAGS: u16 = 0x86;
/// Renegotiation result.
pub const EPP_RENEGOTIATION: u16 = 0x87;
/// Negotiated power.
pub const EPP_CUR_NEGOTIATED_POWER: u16 = 0x89;
/// Requested negotiated power.
pub const EPP_REQ_NEGOTIATED_POWER: u16 = 0x8d;
/// Requested maximum power.
pub const EPP_REQ_MAXIMUM_POWER: u16 = 0x8e;
/// Full-bridge minimum frequency.
pub const FB_MIN_FREQ: u16 = 0x94;
/// Half-bridge ping frequency.
pub const HB_PING_FREQ: u16 = 0x98;
/// Transmit overcurrent protection.
pub const TXOCP: u16 = 0xa0;
/// Operating duty.
pub const OP_DUTY: u16 = 0xa6;
/// Half-bridge minimum frequency.
pub const HB_MIN_FREQ: u16 = 0xa8;
/// Transmitted power.
pub const TX_CUR_PWR: u16 = 0xac;
/// Receiver overvoltage threshold.
pub const OVSET: u16 = 0xb3;
/// Calibration status.
pub const EPP_CAL_STATE: u16 = 0xb8;
/// WPC protocol revision.
pub const WPC_SPEC_REV: u16 = 0xb9;
/// Transmitter manufacturer.
pub const EPP_TX_MFG_CODE: u16 = 0xba;
/// Available proprietary power.
pub const PROP_TX_POTEN_PWR: u16 = 0xc4;
/// Proprietary power request.
pub const PROP_REQ_PWR: u16 = 0xc5;
/// Actual proprietary power.
pub const PROP_CURR_PWR: u16 = 0xc6;
/// Proprietary power step.
pub const PROP_MODE_PWR_STEP: u16 = 0xc7;
/// Negotiation progress.
pub const PROP_MODE_STATUS: u16 = 0xc8;
/// Negotiation error.
pub const PROP_MODE_ERR_STS: u16 = 0xc9;
/// Received power.
pub const RX_CUR_PWR: u16 = 0xce;
/// Transmit foreign-object threshold.
pub const TX_FOD_THRSH: u16 = 0xd4;
/// Communication capacitor switches.
pub const CMFET: u16 = 0xf4;
/// Proprietary transmitter identifier.
pub const PROP_TX_ID: u16 = 0x154;
/// Bridge mode.
pub const TX_FB_HB: u16 = 0x1a0;
/// Resonant frequency trim.
pub const EPP_RF: u16 = 0x27c;
/// Initial transmit current ceiling.
pub const PLIM: u16 = 0x2b8;
/// Receiver current limit.
pub const ILIM: u16 = 0x2c0;
/// Channel header.
pub const CC_WRITE_TYPE: u16 = 0x3f0;
/// Outbound data size.
pub const CC_WRITE_SIZE: u16 = 0x3f2;
/// Inbound data size.
pub const CC_READ_SIZE: u16 = 0x3fa;
/// Outbound channel buffer.
pub const DATA_BUF_WRITE_START: u16 = 0x400;
/// Inbound channel buffer.
pub const DATA_BUF_READ_START: u16 = 0x800;
/// Proprietary packet type.
pub const COM_PACKET_TYPE: u16 = 0x800;
/// Send proprietary packet.
pub const COM_SEND_PP: u16 = 1;
/// End power transfer.
pub const COM_SEND_EOP: u16 = 8;
/// Charge status.
pub const COM_SEND_CSP: u16 = 16;
/// Apply INT_CLEAR.
pub const COM_CLEAR_INT: u16 = 32;
/// Request extended power.
pub const COM_RENEGOTIATE: u16 = 128;
/// Enter proprietary mode.
pub const PROP_MODE_EN_CMD: u16 = 0x100;
/// Request proprietary power.
pub const PROP_REQ_PWR_CMD: u16 = 0x200;
/// Exit transmitter mode.
pub const CMD_TXMODE_EXIT: u16 = 0x200;
/// Send channel data.
pub const COM_CCACTIVATE: u16 = 0x400;
/// Expected identity.
pub const CHIP: u16 = 0x9530;
/// Overtemperature, overcurrent and overvoltage.
pub const PROTECTION: u16 = 0x1c;
/// Receiver interrupts including mode changes.
pub const RX_INTERRUPTS: u16 = 0x93fd;
/// Transmit interrupts.
pub const TX_INTERRUPTS: u16 = 0x9fbf;
/// Receiver attached.
pub const RX_CONNECTED: u16 = 0x800;
/// Transmitter conflict.
pub const TX_CONFLICT: u16 = 2;
/// Excess current on ping.
pub const TX_PING_OCP: u16 = 0x1000;
/// Proprietary status change.
pub const PROP_MODE_STAT: u16 = 0x1000;
/// Communication failure.
pub const CC_ERROR: u16 = 1;
/// Bidirectional channel transmission complete.
pub const CC_SENT: u16 = 0x100;
/// Communication channel inbound message.
pub const CC_RECEIVED: u16 = 0x200;
/// Transmit mode proprietary packet complete.
pub const PP_SENT: u16 = 0x200;
/// Proprietary packet received.
pub const PP_RECEIVED: u16 = 0x8000;
/// Regulated output present.
pub const VOUT_ON: u16 = 0x80;

use windows::core::GUID;

pub const DISCL_EXCLUSIVE: u32 = 0x0000_0001;
#[allow(dead_code)]
pub const DISCL_NONEXCLUSIVE: u32 = 0x0000_0002;
#[allow(dead_code)]
pub const DISCL_FOREGROUND: u32 = 0x0000_0004;
pub const DISCL_BACKGROUND: u32 = 0x0000_0008;

pub const DIDF_ABSAXIS: u32 = 0x0000_0001;

const DIDFT_RELAXIS: u32 = 0x0000_0001;
const DIDFT_ABSAXIS: u32 = 0x0000_0002;
pub const DIDFT_AXIS: u32 = DIDFT_RELAXIS | DIDFT_ABSAXIS;
pub const DIDFT_ANYINSTANCE: u32 = 0x00FF_FF00;

pub const DIEFF_OBJECTOFFSETS: u32 = 0x0000_0002;
pub const DIEFF_CARTESIAN: u32 = 0x0000_0010;

pub const DI_INFINITE: u32 = 0xFFFF_FFFF;
pub const DIEB_NOTRIGGER: u32 = 0xFFFF_FFFF;

pub const DIEP_TYPESPECIFICPARAMS: u32 = 0x0000_0100;

pub const DIEDFL_ATTACHEDONLY: u32 = 0x0000_0001;
pub const DI8DEVCLASS_GAMECTRL: u32 = 4;

pub const DIRECTINPUT_VERSION: u32 = 0x0800;

// DirectInput property IDs are small integers reinterpreted as GUID
// pointers (the `MAKEDIPROP` macro in dinput.h), not real GUIDs — never
// dereferenced, just passed through to Get/SetProperty by value.
pub const DIPROP_RANGE: usize = 4;

// IDirectInputDevice8::GetProperty/SetProperty DIPROPHEADER.dwHow. NOTE: 2 is
// DIPH_BYID, not this one — same easy-mixup shape as the DISCL_*/DIEP_*
// constants that were also wrong at first; double-checked against dinput.h.
pub const DIPH_BYOFFSET: u32 = 0x0000_0001;

pub const GUID_XAXIS: GUID = GUID::from_values(
    0xA36D_02E0,
    0xC9F3,
    0x11CF,
    [0xBF, 0xC7, 0x44, 0x45, 0x53, 0x54, 0x00, 0x00],
);

pub const GUID_CONSTANT_FORCE: GUID = GUID::from_values(
    0x1354_1C20,
    0x8E33,
    0x11D0,
    [0x9A, 0xD0, 0x00, 0xA0, 0xC9, 0xA0, 0x6E, 0x35],
);

mod consts;

use std::ffi::c_void;
use std::mem::size_of;
use std::time::{Duration, Instant};

use anyhow::{Context, Result};
use windows::core::{w, Interface, BOOL, GUID, PCWSTR};
use windows::Win32::Devices::HumanInterfaceDevice::{
    DirectInput8Create, DICONSTANTFORCE, DIDATAFORMAT, DIDEVICEINSTANCEW, DIEFFECT,
    IDirectInput8W, IDirectInputDevice8W, IDirectInputEffect, DIOBJECTDATAFORMAT, DIPROPHEADER,
    DIPROPRANGE,
};
use windows::Win32::Foundation::{HWND, LPARAM, LRESULT, WPARAM};
use windows::Win32::System::LibraryLoader::GetModuleHandleW;
use windows::Win32::UI::WindowsAndMessaging::{
    CreateWindowExW, DefWindowProcW, RegisterClassW, CW_USEDEFAULT, WINDOW_EX_STYLE, WNDCLASSW,
    WS_OVERLAPPED,
};

use consts::*;

struct DeviceInfo {
    instance_guid: GUID,
    product_name: String,
}

pub struct WheelDevice {
    device: IDirectInputDevice8W,
    effect: IDirectInputEffect,
    product_name: String,
    axis_min: i32,
    axis_max: i32,
}

// SAFETY: the underlying IDirectInputDevice8W/IDirectInputEffect COM objects
// are only ever touched through `&self` methods that call thread-safe
// DirectInput APIs (SetParameters etc. are documented as safe to call from
// any thread once acquired); we never hand out `&mut` access across threads.
unsafe impl Send for WheelDevice {}
unsafe impl Sync for WheelDevice {}

impl WheelDevice {
    pub fn open(name_filter: Option<&str>) -> Result<Self> {
        unsafe {
            let hinstance = windows::Win32::Foundation::HINSTANCE(
                GetModuleHandleW(PCWSTR::null())
                    .context("GetModuleHandleW failed")?
                    .0,
            );

            let mut idi8: Option<IDirectInput8W> = None;
            DirectInput8Create(
                hinstance,
                DIRECTINPUT_VERSION,
                &IDirectInput8W::IID,
                &mut idi8 as *mut _ as *mut *mut c_void,
                None,
            )
            .context("DirectInput8Create failed")?;
            let idi8 = idi8.context("DirectInput8Create returned no interface")?;

            let mut devices: Vec<DeviceInfo> = Vec::new();
            idi8.EnumDevices(
                DI8DEVCLASS_GAMECTRL,
                Some(enum_devices_callback),
                &mut devices as *mut Vec<DeviceInfo> as *mut c_void,
                DIEDFL_ATTACHEDONLY,
            )
            .context("IDirectInput8::EnumDevices failed")?;

            if devices.is_empty() {
                anyhow::bail!(
                    "no force-feedback capable DirectInput devices found (is the wheel plugged in and its driver installed?)"
                );
            }

            for d in &devices {
                tracing::debug!(device = %d.product_name, "found force-feedback capable device");
            }

            let chosen_index = match name_filter {
                Some(filter) => {
                    let filter_lower = filter.to_ascii_lowercase();
                    devices
                        .iter()
                        .position(|d| d.product_name.to_ascii_lowercase().contains(&filter_lower))
                        .with_context(|| {
                            let available = devices
                                .iter()
                                .map(|d| d.product_name.as_str())
                                .collect::<Vec<_>>()
                                .join(", ");
                            format!("no FFB device matching '{filter}' found (available: {available})")
                        })?
                }
                None => 0,
            };
            let chosen = &devices[chosen_index];

            tracing::info!(device = %chosen.product_name, "opening force-feedback device");

            let mut device_opt: Option<IDirectInputDevice8W> = None;
            idi8.CreateDevice(&chosen.instance_guid, &mut device_opt, None)
                .context("IDirectInput8::CreateDevice failed")?;
            let device = device_opt.context("CreateDevice returned no interface")?;

            let mut objects = [DIOBJECTDATAFORMAT {
                pguid: &GUID_XAXIS,
                dwOfs: 0,
                dwType: DIDFT_AXIS | DIDFT_ANYINSTANCE,
                dwFlags: 0,
            }];
            let mut data_format = DIDATAFORMAT {
                dwSize: size_of::<DIDATAFORMAT>() as u32,
                dwObjSize: size_of::<DIOBJECTDATAFORMAT>() as u32,
                dwFlags: DIDF_ABSAXIS,
                dwDataSize: size_of::<i32>() as u32,
                dwNumObjs: objects.len() as u32,
                rgodf: objects.as_mut_ptr(),
            };
            device
                .SetDataFormat(&mut data_format)
                .context("IDirectInputDevice8::SetDataFormat failed")?;

            let mut axis_range = DIPROPRANGE {
                diph: DIPROPHEADER {
                    dwSize: size_of::<DIPROPRANGE>() as u32,
                    dwHeaderSize: size_of::<DIPROPHEADER>() as u32,
                    dwObj: 0, // byte offset of the X axis in our data format
                    dwHow: DIPH_BYOFFSET,
                },
                lMin: -32768,
                lMax: 32767,
            };
            device
                .GetProperty(DIPROP_RANGE as *const GUID, &mut axis_range.diph)
                .context("IDirectInputDevice8::GetProperty(DIPROP_RANGE) failed")?;
            let (axis_min, axis_max) = (axis_range.lMin, axis_range.lMax);

            let hwnd = create_message_window(hinstance).context("creating hidden window for DirectInput")?;
            device
                .SetCooperativeLevel(hwnd, DISCL_EXCLUSIVE | DISCL_BACKGROUND)
                .context("IDirectInputDevice8::SetCooperativeLevel failed")?;
            device.Acquire().context("IDirectInputDevice8::Acquire failed")?;

            let mut axes: [u32; 1] = [0];
            let mut direction: [i32; 1] = [1];
            let mut constant_force = DICONSTANTFORCE { lMagnitude: 0 };
            let mut effect_params = DIEFFECT {
                dwSize: size_of::<DIEFFECT>() as u32,
                dwFlags: DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS,
                dwDuration: DI_INFINITE,
                dwSamplePeriod: 0,
                dwGain: 10000,
                dwTriggerButton: DIEB_NOTRIGGER,
                dwTriggerRepeatInterval: 0,
                cAxes: 1,
                rgdwAxes: axes.as_mut_ptr(),
                rglDirection: direction.as_mut_ptr(),
                lpEnvelope: std::ptr::null_mut(),
                cbTypeSpecificParams: size_of::<DICONSTANTFORCE>() as u32,
                lpvTypeSpecificParams: &mut constant_force as *mut _ as *mut c_void,
                dwStartDelay: 0,
            };

            let mut effect_opt: Option<IDirectInputEffect> = None;
            device
                .CreateEffect(&GUID_CONSTANT_FORCE, &mut effect_params, &mut effect_opt, None)
                .context("IDirectInputDevice8::CreateEffect(GUID_ConstantForce) failed")?;
            let effect = effect_opt.context("CreateEffect returned no interface")?;

            effect.Download().context("IDirectInputEffect::Download failed")?;
            effect.Start(1, 0).context("IDirectInputEffect::Start failed")?;

            Ok(Self {
                device,
                effect,
                product_name: chosen.product_name.clone(),
                axis_min,
                axis_max,
            })
        }
    }

    pub fn product_name(&self) -> &str {
        &self.product_name
    }

    pub fn set_torque(&self, normalized: f32) -> Result<()> {
        let magnitude = (normalized.clamp(-1.0, 1.0) * 10000.0) as i32;
        let mut constant_force = DICONSTANTFORCE { lMagnitude: magnitude };
        let mut effect_params = DIEFFECT {
            dwSize: size_of::<DIEFFECT>() as u32,
            cbTypeSpecificParams: size_of::<DICONSTANTFORCE>() as u32,
            lpvTypeSpecificParams: &mut constant_force as *mut _ as *mut c_void,
            ..Default::default()
        };
        unsafe {
            self.effect.SetParameters(&mut effect_params, DIEP_TYPESPECIFICPARAMS)?;
        }
        Ok(())
    }

    /// Returns the wheel's current X-axis position, normalized to -1.0..1.0
    /// using the axis range queried at `open()` time. Does not track
    /// velocity itself — callers with their own tick timing (like
    /// `ffb_loop`) derive that from consecutive positions and their own
    /// delta time.
    pub fn poll_axis(&self) -> Result<f32> {
        unsafe {
            // Some drivers return an error here for non-buffered devices;
            // that's expected and harmless, so it's intentionally ignored
            // rather than propagated.
            let _ = self.device.Poll();

            let mut raw_x: i32 = 0;
            self.device
                .GetDeviceState(size_of::<i32>() as u32, &mut raw_x as *mut i32 as *mut c_void)
                .context("IDirectInputDevice8::GetDeviceState failed")?;

            let range = (self.axis_max - self.axis_min) as f32;
            if range <= 0.0 {
                return Ok(0.0);
            }

            let normalized = ((raw_x - self.axis_min) as f32 / range) * 2.0 - 1.0;
            Ok(normalized.clamp(-1.0, 1.0))
        }
    }
}

impl Drop for WheelDevice {
    fn drop(&mut self) {
        unsafe {
            let _ = self.effect.Stop();
            let _ = self.device.Unacquire();
        }
    }
}

unsafe fn create_message_window(hinstance: windows::Win32::Foundation::HINSTANCE) -> Result<HWND> {
    unsafe {
        let class_name = w!("lmu_sucks_directinput_window");

        let wc = WNDCLASSW {
            lpfnWndProc: Some(wnd_proc),
            hInstance: hinstance,
            lpszClassName: class_name,
            ..Default::default()
        };

        RegisterClassW(&wc);

        CreateWindowExW(
            WINDOW_EX_STYLE(0),
            class_name,
            w!("lmu_sucks DirectInput window"),
            WS_OVERLAPPED,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            None,
            None,
            Some(hinstance),
            None,
        )
        .context("CreateWindowExW failed")
    }
}

unsafe extern "system" fn wnd_proc(hwnd: HWND, msg: u32, wparam: WPARAM, lparam: LPARAM) -> LRESULT {
    unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) }
}

unsafe extern "system" fn enum_devices_callback(
    device_instance: *mut DIDEVICEINSTANCEW,
    lparam: *mut c_void,
) -> BOOL {
    unsafe {
        let devices = &mut *(lparam as *mut Vec<DeviceInfo>);

        if let Some(instance) = device_instance.as_ref()
            && instance.guidFFDriver != GUID::default() {
                let name = String::from_utf16_lossy(&instance.tszProductName)
                    .trim_end_matches('\0')
                    .to_string();
                devices.push(DeviceInfo {
                    instance_guid: instance.guidInstance,
                    product_name: name,
                });
            }
    }

    BOOL(1)
}

pub fn run_sine_sweep(device: &WheelDevice, duration: Duration, frequency_hz: f32, peak_normalized: f32) -> Result<()> {
    let start = Instant::now();
    let tick = Duration::from_millis(2);

    while start.elapsed() < duration {
        let t = start.elapsed().as_secs_f32();
        let torque = peak_normalized * (2.0 * std::f32::consts::PI * frequency_hz * t).sin();
        device.set_torque(torque)?;
        std::thread::sleep(tick);
    }

    device.set_torque(0.0)?;

    Ok(())
}

use std::ffi::c_void;

use anyhow::{Context, Result};
use windows::core::PCWSTR;
use windows::Win32::Foundation::CloseHandle;
use windows::Win32::Foundation::HANDLE;
use windows::Win32::System::Memory::{MapViewOfFile, OpenFileMappingW, UnmapViewOfFile, FILE_MAP_READ};

pub(crate) struct SharedMemoryView {
    handle: HANDLE,
    view: *const c_void,
}

impl SharedMemoryView {
    pub(crate) fn open(name: &str) -> Result<Self> {
        let wide_name: Vec<u16> = name.encode_utf16().chain(std::iter::once(0)).collect();

        unsafe {
            let handle = OpenFileMappingW(FILE_MAP_READ.0, false, PCWSTR(wide_name.as_ptr()))
                .with_context(|| format!("OpenFileMappingW('{name}') failed"))?;

            let mapped = MapViewOfFile(handle, FILE_MAP_READ, 0, 0, 0);

            if mapped.Value.is_null() {
                let _ = CloseHandle(handle);
                anyhow::bail!("MapViewOfFile('{name}') returned a null view");
            }

            Ok(Self {
                handle,
                view: mapped.Value,
            })
        }
    }

    pub(crate) unsafe fn read<T: Copy>(&self) -> T {
        unsafe { self.read_at(0) }
    }

    /// # Safety
    /// The caller must ensure the mapped section is at least
    /// `byte_offset + size_of::<T>()` bytes, and that `T`'s field layout
    /// matches the producer's struct exactly at that offset (repr(C), same
    /// field order/types).
    pub(crate) unsafe fn read_at<T: Copy>(&self, byte_offset: usize) -> T {
        unsafe { std::ptr::read_unaligned((self.view as *const u8).add(byte_offset) as *const T) }
    }
}

impl Drop for SharedMemoryView {
    fn drop(&mut self) {
        unsafe {
            let _ = UnmapViewOfFile(windows::Win32::System::Memory::MEMORY_MAPPED_VIEW_ADDRESS {
                Value: self.view as *mut c_void,
            });
            let _ = CloseHandle(self.handle);
        }
    }
}

// SAFETY: the view is a read-only mapping and `HANDLE` is just an opaque
// kernel handle; nothing here mutates shared state across threads.
unsafe impl Send for SharedMemoryView {}

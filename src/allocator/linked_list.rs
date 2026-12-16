use crate::memory::KernelMapper;
use core::{
    alloc::{GlobalAlloc, Layout},
    ptr::NonNull,
};
use linked_list_allocator::Heap;
use spin::Mutex;

use core::sync::atomic::{AtomicU64, Ordering};
pub static ALLOC_CYC: AtomicU64 = AtomicU64::new(0);
pub static ALLOC_CNT: AtomicU64 = AtomicU64::new(0);
pub static DEALLOC_CYC: AtomicU64 = AtomicU64::new(0);
pub static DEALLOC_CNT: AtomicU64 = AtomicU64::new(0);
#[inline(always)]
fn tsc() -> u64 {
    #[cfg(target_arch = "x86_64")]
    unsafe {
        core::arch::x86_64::_rdtsc()
    }
    #[cfg(not(target_arch = "x86_64"))]
    0
}

static HEAP: Mutex<Option<Heap>> = Mutex::new(None);

pub struct Allocator;

impl Allocator {
    pub unsafe fn init(offset: usize, size: usize) {
        unsafe {
            *HEAP.lock() = Some(Heap::new(offset, size));
        }
    }
}

unsafe impl GlobalAlloc for Allocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let t0 = tsc();
        let r = unsafe { self.alloc_inner(layout) };
        ALLOC_CYC.fetch_add(tsc().wrapping_sub(t0), Ordering::Relaxed);
        ALLOC_CNT.fetch_add(1, Ordering::Relaxed);
        r
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        let t0 = tsc();
        unsafe { self.dealloc_inner(ptr, layout) };
        DEALLOC_CYC.fetch_add(tsc().wrapping_sub(t0), Ordering::Relaxed);
        DEALLOC_CNT.fetch_add(1, Ordering::Relaxed);
    }
}

impl Allocator {
    unsafe fn alloc_inner(&self, layout: Layout) -> *mut u8 {
        unsafe {
            while let Some(ref mut heap) = *HEAP.lock() {
                match heap.allocate_first_fit(layout) {
                    Ok(ptr) => return ptr.as_ptr(),
                    Err(()) => {
                        let size = heap.size();
                        super::map_heap(
                            &mut KernelMapper::lock_rw(),
                            crate::kernel_heap_offset() + size,
                            super::KERNEL_HEAP_SIZE,
                        );
                        heap.extend(super::KERNEL_HEAP_SIZE);
                    }
                }
            }
            panic!("__rust_allocate: heap not initialized");
        }
    }

    unsafe fn dealloc_inner(&self, ptr: *mut u8, layout: Layout) {
        unsafe {
            HEAP.lock()
                .as_mut()
                .expect("heap not initialized")
                .deallocate(NonNull::new_unchecked(ptr), layout)
        }
    }
}

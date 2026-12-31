//! A limit on memory. A damaged RAW can claim any size, and the decoder believes it: one photo took 8 GB. Past the limit this
//! program ends, and the app says that the photo can't be read. Measured: 35 bytes a pixel, the largest piece 12, so a whole 150-megapixel RAW takes 5.2 GB and 1.8 GB.
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

const ONE: usize = 3 << 30;
const ALL: usize = 8 << 30;
static NOW: AtomicUsize = AtomicUsize::new(0);
pub struct Capped;
fn take(n: usize) -> bool { if n > ONE { return false; } if NOW.fetch_add(n, Relaxed) + n > ALL { NOW.fetch_sub(n, Relaxed); return false; } true }
// SAFETY: every call goes to the system's allocator unchanged; null, which means "no memory", is allowed by the contract.
unsafe impl GlobalAlloc for Capped {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 { if !take(l.size()) { return std::ptr::null_mut(); } let p = System.alloc(l); if p.is_null() { NOW.fetch_sub(l.size(), Relaxed); } p }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 { if !take(l.size()) { return std::ptr::null_mut(); } let p = System.alloc_zeroed(l); if p.is_null() { NOW.fetch_sub(l.size(), Relaxed); } p }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) { System.dealloc(p, l); NOW.fetch_sub(l.size(), Relaxed); }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        if !take(n) { return std::ptr::null_mut(); }
        let q = System.realloc(p, l, n); NOW.fetch_sub(if q.is_null() { n } else { l.size() }, Relaxed); q
    }
}

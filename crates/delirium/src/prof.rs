use std::alloc::{GlobalAlloc, Layout, System};
use std::arch::x86_64::_rdtsc;
pub const N: usize = 16;
pub static mut T: [u64; N] = [0; N];
pub static mut C: [u64; N] = [0; N];
static mut STACK: [(usize, u64); 64] = [(0, 0); 64];
static mut TOP: usize = 0;
pub static mut A: [u64; 3] = [0; 3];
pub struct On;
#[inline(always)]
pub fn on(id: usize) -> On { unsafe {
    let t = _rdtsc();
    if TOP > 0 { let (p, s) = STACK[TOP - 1]; T[p] += t - s; }
    STACK[TOP] = (id, _rdtsc()); TOP += 1; C[id] += 1; On
} }
impl Drop for On { #[inline(always)] fn drop(&mut self) { unsafe {
    let t = _rdtsc(); TOP -= 1; let (p, s) = STACK[TOP]; T[p] += t - s;
    if TOP > 0 { STACK[TOP - 1].1 = _rdtsc(); }
} } }
pub struct Count;
unsafe impl GlobalAlloc for Count {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 { unsafe { let t = _rdtsc(); let p = System.alloc(l); A[0] += 1; A[1] += l.size() as u64; A[2] += _rdtsc() - t; p } }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) { unsafe { let t = _rdtsc(); System.dealloc(p, l); A[2] += _rdtsc() - t; } }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 { unsafe { let t = _rdtsc(); let p = System.realloc(p, l, n); A[0] += 1; A[2] += _rdtsc() - t; p } }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 { unsafe { let t = _rdtsc(); let p = System.alloc_zeroed(l); A[0] += 1; A[1] += l.size() as u64; A[2] += _rdtsc() - t; p } }
}
#[global_allocator]
static G: Count = Count;

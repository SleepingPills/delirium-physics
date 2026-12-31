//! A step asks for some five hundred small pieces of memory and gives them back at once, a quarter of its time. This keeps
//! them: every agent has a stock of its own, which stands in for the system while the agent steps, on whatever thread, and
//! goes when the agent goes. Outside a step nothing is kept.
//!
//! Every piece up to `MOST` is as large as its class, wherever it was asked for, so it may be given back anywhere.

use std::alloc::{GlobalAlloc, Layout, System};
use std::ptr::null_mut;
use std::sync::atomic::{AtomicU32, Ordering};

const GRAIN: usize = 64;
const FINE: usize = 32;
const CLASSES: usize = FINE + 5;
const MOST: usize = (GRAIN * FINE) << 5;
/// What an agent keeps at most, bytes.
const FULL: usize = 2 << 20;

/// The class of a size and what its pieces hold: steps of `GRAIN` up to 2 KB, then doubling up to 64 KB.
fn class(l: &Layout) -> Option<(usize, usize)> {
    let n = l.size();
    if n == 0 || n > MOST || l.align() > 16 {
        return None;
    }
    if n <= GRAIN * FINE {
        let c = (n - 1) / GRAIN;
        return Some((c, (c + 1) * GRAIN));
    }
    let k = ((n - 1) / (GRAIN * FINE)).ilog2() as usize;
    Some((FINE + k, (GRAIN * FINE) << (k + 1)))
}

fn room(size: usize) -> Layout {
    // SAFETY: a power of two, and sizes far below the limit
    unsafe { Layout::from_size_align_unchecked(size, 16) }
}

/// Pieces that wait for the next step, chained through their first bytes.
pub(crate) struct Stock {
    heads: [*mut u8; CLASSES],
    bytes: usize,
}

impl Default for Stock {
    fn default() -> Self {
        Stock { heads: [null_mut(); CLASSES], bytes: 0 }
    }
}

impl Drop for Stock {
    fn drop(&mut self) {
        for (c, head) in self.heads.iter_mut().enumerate() {
            let size = if c < FINE { (c + 1) * GRAIN } else { (GRAIN * FINE) << (c - FINE + 1) };
            while !head.is_null() {
                // SAFETY: only `give` puts pieces here, each from `System` with this layout
                unsafe {
                    let next = *(*head as *mut *mut u8);
                    System.dealloc(*head, room(size));
                    *head = next;
                }
            }
        }
    }
}

// The toolchain has no thread locals of its own for this target, and those of std ask for memory themselves
#[link(name = "kernel32")]
unsafe extern "system" {
    fn TlsAlloc() -> u32;
    fn TlsGetValue(index: u32) -> *mut Stock;
    fn TlsSetValue(index: u32, value: *mut Stock) -> i32;
}
const NO_INDEX: u32 = u32::MAX;
static INDEX: AtomicU32 = AtomicU32::new(NO_INDEX);

/// Called before the first step.
pub(crate) fn prepare() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| INDEX.store(unsafe { TlsAlloc() }, Ordering::Release));
}

fn stock() -> *mut Stock {
    let i = INDEX.load(Ordering::Acquire);
    if i == NO_INDEX { null_mut() } else { unsafe { TlsGetValue(i) } }
}

/// While this lives, the thread takes from the stock and gives to it.
pub(crate) struct Use(*mut Stock);

impl Use {
    /// `s` has to outlive this and may serve one thread at a time, which holds for an agent that steps.
    pub(crate) unsafe fn of(s: *mut Stock) -> Use {
        let was = stock();
        let i = INDEX.load(Ordering::Acquire);
        if i != NO_INDEX {
            unsafe { TlsSetValue(i, s) };
        }
        Use(was)
    }
}

impl Drop for Use {
    fn drop(&mut self) {
        let i = INDEX.load(Ordering::Acquire);
        if i != NO_INDEX {
            unsafe { TlsSetValue(i, self.0) };
        }
    }
}

pub struct Stocked;

// SAFETY: pieces come from `System`, at least as large as asked for and aligned to 16, and are in one place only: with
// whoever asked, or in one stock
unsafe impl GlobalAlloc for Stocked {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let Some((c, size)) = class(&l) else { return unsafe { System.alloc(l) } };
        if let Some(s) = unsafe { stock().as_mut() } {
            let p = s.heads[c];
            if !p.is_null() {
                s.heads[c] = unsafe { *(p as *mut *mut u8) };
                s.bytes -= size;
                return p;
            }
        }
        unsafe { System.alloc(room(size)) }
    }

    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        let Some((c, size)) = class(&l) else { return unsafe { System.dealloc(p, l) } };
        if let Some(s) = unsafe { stock().as_mut() } {
            if s.bytes + size <= FULL {
                unsafe { *(p as *mut *mut u8) = s.heads[c] };
                s.heads[c] = p;
                s.bytes += size;
                return;
            }
        }
        unsafe { System.dealloc(p, room(size)) }
    }

    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        // SAFETY: the caller promises that `n` fits a layout
        let new = unsafe { Layout::from_size_align_unchecked(n, l.align()) };
        match (class(&l), class(&new)) {
            (Some(a), Some(b)) if a == b => p,
            (None, None) => unsafe { System.realloc(p, l, n) },
            _ => unsafe {
                let to = self.alloc(new);
                if !to.is_null() {
                    std::ptr::copy_nonoverlapping(p, to, l.size().min(n));
                    self.dealloc(p, l);
                }
                to
            },
        }
    }
}

#[global_allocator]
static MEMORY: Stocked = Stocked;

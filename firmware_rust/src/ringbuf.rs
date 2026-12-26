//! Lock-free power-of-two single-producer / single-consumer (SPSC) ring buffer.
//!
//! Uses `Acquire`/`Release` atomic head/tail indices for zero-copy ISR <-> main
//! transfers without masking high-priority ISRs. Methods that reset both
//! indices (`reset`) must be called with the producer/consumer mutually excluded
//! (e.g. inside a `BASEPRI` critical section).

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicUsize, Ordering};

/// Power-of-two byte ring buffer storing up to `N - 1` bytes.
pub struct RingBuf<const N: usize> {
    buf: UnsafeCell<[u8; N]>,
    head: AtomicUsize,
    tail: AtomicUsize,
}

// SAFETY: Concurrent access is restricted to single-producer (`push*`) /
// single-consumer (`pop*`/`peek`/`discard_all`) or external critical sections.
unsafe impl<const N: usize> Sync for RingBuf<N> {}

impl<const N: usize> RingBuf<N> {
    const MASK: usize = {
        assert!(
            N >= 2 && N.is_power_of_two(),
            "RingBuf capacity must be a power of two >= 2"
        );
        N - 1
    };

    /// Creates an empty ring buffer (usable in `static` initializers).
    pub const fn new() -> Self {
        let _ = Self::MASK;
        Self {
            buf: UnsafeCell::new([0u8; N]),
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        }
    }

    #[inline]
    pub fn used(&self) -> usize {
        let head = self.head.load(Ordering::Acquire);
        let tail = self.tail.load(Ordering::Acquire);
        head.wrapping_sub(tail) & Self::MASK
    }

    #[inline]
    pub fn free(&self) -> usize {
        Self::MASK - self.used()
    }

    /// Resets both `head` and `tail` to 0.
    ///
    /// Caller must ensure no concurrent producer or consumer is active.
    #[inline]
    pub fn reset(&self) {
        self.head.store(0, Ordering::Release);
        self.tail.store(0, Ordering::Release);
    }

    /// Consumer-only discard: advances `tail` to current `head`.
    #[inline]
    pub fn discard_all(&self) {
        let head = self.head.load(Ordering::Acquire);
        self.tail.store(head, Ordering::Release);
    }

    /// Pushes a single byte; returns `false` if full.
    #[inline]
    pub fn push_byte(&self, byte: u8) -> bool {
        let head = self.head.load(Ordering::Relaxed);
        let next_head = (head + 1) & Self::MASK;
        if next_head == self.tail.load(Ordering::Acquire) {
            return false;
        }
        unsafe {
            (*self.buf.get())[head] = byte;
        }
        self.head.store(next_head, Ordering::Release);
        true
    }

    /// Pops a single byte, or `None` if empty.
    #[inline]
    pub fn pop_byte(&self) -> Option<u8> {
        let tail = self.tail.load(Ordering::Relaxed);
        if tail == self.head.load(Ordering::Acquire) {
            return None;
        }
        let byte = unsafe { (*self.buf.get())[tail] };
        self.tail.store((tail + 1) & Self::MASK, Ordering::Release);
        Some(byte)
    }

    /// Pushes up to `src.len()` bytes and returns the number written.
    pub fn push(&self, src: &[u8]) -> usize {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        let avail = Self::MASK - (head.wrapping_sub(tail) & Self::MASK);
        let len = src.len().min(avail);
        if len == 0 {
            return 0;
        }

        let first = (N - head).min(len);
        unsafe {
            let buf = &mut *self.buf.get();
            buf[head..head + first].copy_from_slice(&src[..first]);
            if len > first {
                buf[..len - first].copy_from_slice(&src[first..len]);
            }
        }
        self.head
            .store((head + len) & Self::MASK, Ordering::Release);
        len
    }

    /// Peeks up to `dst.len()` bytes without advancing `tail`.
    pub fn peek(&self, dst: &mut [u8]) -> usize {
        let head = self.head.load(Ordering::Acquire);
        let tail = self.tail.load(Ordering::Relaxed);
        let avail = head.wrapping_sub(tail) & Self::MASK;
        let len = dst.len().min(avail);
        if len == 0 {
            return 0;
        }

        let first = (N - tail).min(len);
        unsafe {
            let buf = &*self.buf.get();
            dst[..first].copy_from_slice(&buf[tail..tail + first]);
            if len > first {
                dst[first..len].copy_from_slice(&buf[..len - first]);
            }
        }
        len
    }

    /// Pops up to `dst.len()` bytes and returns the number read.
    pub fn pop(&self, dst: &mut [u8]) -> usize {
        let head = self.head.load(Ordering::Acquire);
        let tail = self.tail.load(Ordering::Relaxed);
        let avail = head.wrapping_sub(tail) & Self::MASK;
        let len = dst.len().min(avail);
        if len == 0 {
            return 0;
        }

        let first = (N - tail).min(len);
        unsafe {
            let buf = &*self.buf.get();
            dst[..first].copy_from_slice(&buf[tail..tail + first]);
            if len > first {
                dst[first..len].copy_from_slice(&buf[..len - first]);
            }
        }
        self.tail
            .store((tail + len) & Self::MASK, Ordering::Release);
        len
    }
}

impl<const N: usize> Default for RingBuf<N> {
    fn default() -> Self {
        Self::new()
    }
}

//! Staggered +48 V phantom power queue.
//!
//! The SoundGrid side may switch all 32 channels in one frame (DSPro `Cmd 0x02`, no
//! send delay); the protocol layer echoes immediately. Physically, switching *off*
//! happens at once, while switching *on* admits at most `per_slot` channels per
//! `slot_ms` window so the phantom supply never sees a 32-channel inrush.

pub const CHANNELS: usize = 32;
/// Default admission window (80..100 ms recommended).
pub const DEFAULT_SLOT_MS: u32 = 100;
/// Default channels switched on per window (1..2 recommended).
pub const DEFAULT_PER_SLOT: u8 = 1;

#[derive(Clone, Debug)]
pub struct PhantomRamp {
    want: u32,
    applied: u32,
    queued: u32,
    queue: [u8; CHANNELS],
    head: u8,
    len: u8,
    last_on_ms: Option<u32>,
    slot_ms: u32,
    per_slot: u8,
}

impl PhantomRamp {
    pub const fn new(slot_ms: u32, per_slot: u8) -> Self {
        Self {
            want: 0,
            applied: 0,
            queued: 0,
            queue: [0; CHANNELS],
            head: 0,
            len: 0,
            last_on_ms: None,
            slot_ms,
            per_slot,
        }
    }

    /// Phantom state currently applied to the hardware (bit `n` = input `n + 1`).
    pub const fn applied(&self) -> u32 {
        self.applied
    }

    /// Requested phantom state.
    pub const fn wanted(&self) -> u32 {
        self.want
    }

    /// Channels still waiting for their admission window.
    pub const fn pending(&self) -> u8 {
        self.len
    }

    /// Cancel pending unapplied +48 V turn-on requests while preserving already-applied channels.
    pub fn cancel_pending(&mut self) {
        self.want = self.applied;
        self.queued = 0;
        self.head = 0;
        self.len = 0;
    }

    /// Record a request; returns immediately (the protocol echo must not wait).
    pub fn request(&mut self, ch: usize, on: bool) {
        if ch >= CHANNELS {
            return;
        }
        let bit = 1u32 << ch;
        if on {
            self.want |= bit;
            if self.applied & bit == 0 && self.queued & bit == 0 {
                let tail = (usize::from(self.head) + usize::from(self.len)) % CHANNELS;
                self.queue[tail] = ch as u8;
                self.len += 1;
                self.queued |= bit;
            }
        } else {
            // Stale queue entries are skipped lazily when popped.
            self.want &= !bit;
        }
    }

    /// Apply due changes; returns the new applied mask when it changed.
    pub fn poll(&mut self, now_ms: u32) -> Option<u32> {
        let before = self.applied;
        // Off: immediately.
        self.applied &= self.want;
        // On: rate limited.
        let due = match self.last_on_ms {
            None => true,
            Some(t) => now_ms.wrapping_sub(t) >= self.slot_ms,
        };
        if due {
            let mut admitted = 0u8;
            while admitted < self.per_slot && self.len > 0 {
                let ch = self.queue[usize::from(self.head)];
                self.head = ((usize::from(self.head) + 1) % CHANNELS) as u8;
                self.len -= 1;
                let bit = 1u32 << ch;
                self.queued &= !bit;
                if self.want & bit != 0 && self.applied & bit == 0 {
                    self.applied |= bit;
                    admitted += 1;
                }
            }
            if admitted > 0 {
                self.last_on_ms = Some(now_ms);
            }
        }
        (self.applied != before).then_some(self.applied)
    }
}

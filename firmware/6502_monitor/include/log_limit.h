/**
 * log_limit.h -- token bucket of the 6502_monitor log rate limit
 *
 * Plain C, no Arduino / ESP-IDF dependency, so that the same code runs in the
 * bus loop on Core 1 and in a host test.
 *
 * A bucket holds a credit in lines (16.16 fixed point, at most `cap` lines).
 * Every tick (1 ms) the credit grows by `rate / 1000` lines; every line
 * handed to the log takes one.  A class of lines may only take a line while
 * more than `reserve` whole lines are left, so that the lines of a flood
 * (the RAM window) run dry first and the rarer, more important ones
 * (registers, latch) keep a reserve.
 *
 * The tick is driven by the 32-bit CCOUNT.  The bus loop calls
 * ticker_due() every bus cycle (~560 ns), which keeps the signed compare
 * clear of a wrapped difference; while there is no bus clock at all the
 * ticker (and the buckets) stand still, and after more than ~9 s of that
 * the ticker needs up to as long again to catch up.
 */
#ifndef LOG_LIMIT_H
#define LOG_LIMIT_H

#include <stdint.h>

#define LL_INLINE static inline __attribute__((always_inline))

typedef struct {
    uint32_t credit;   // lines << 16
} LogBucket;

typedef struct {
    uint32_t next;     // CCOUNT of the next tick
} LogTicker;

LL_INLINE void bucket_init(LogBucket *b, uint32_t cap)
{
    b->credit = cap << 16;
}

// One tick: add `per_tick` (lines << 16), up to `cap` lines.
LL_INLINE void bucket_add(LogBucket *b, uint32_t per_tick, uint32_t cap)
{
    const uint32_t c   = b->credit + per_tick;
    const uint32_t max = cap << 16;
    b->credit          = (c > max) ? max : c;
}

// Take one line if more than `reserve` whole lines are left.
LL_INLINE uint32_t bucket_take(LogBucket *b, uint32_t reserve)
{
    if ((b->credit >> 16) > reserve)
    {
        b->credit -= 1u << 16;
        return 1;
    }
    return 0;
}

LL_INLINE void ticker_init(LogTicker *t, uint32_t now, uint32_t interval)
{
    t->next = now + interval;
}

// True once per `interval` CPU cycles (at most once per call).
LL_INLINE uint32_t ticker_due(LogTicker *t, uint32_t now, uint32_t interval)
{
    if ((int32_t)(now - t->next) >= 0)
    {
        t->next += interval;
        return 1;
    }
    return 0;
}

#endif  // LOG_LIMIT_H

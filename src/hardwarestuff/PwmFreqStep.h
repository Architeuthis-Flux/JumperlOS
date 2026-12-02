// SPDX-License-Identifier: MIT
#ifndef PWMFREQSTEP_H
#define PWMFREQSTEP_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// The GPIO PWM frequency editor (RoutableGpio.cpp, gpioPwmParamAdjust): what a
// pin can really generate, the wheel's step law over that, the readout, and
// the parse for a frequency typed on the terminal. Pure, so
// test/test_pwm_freq_step/pwm_freq_step_check.c runs these very functions on
// the host - and setupPWM / setupSlowPWM call the same two "what does this
// request become" functions, so the readout and the pin cannot disagree.
//
// Requests run from 0.01 Hz to 62.5 MHz. A fixed step is useless across nine
// decades and a fixed percentage never lands on a round number, so the step is
// a DIGIT of the value and the gear picks which one:
//
//   gear 0  the last digit the readout shows. Below 1 kHz that is three
//           digits - thousandths below 1 Hz, hundredths below 10, tenths
//           below 100, whole hertz to 999 (Kevin, 2026-11-23) - and from
//           1 kHz the fourth digit of the engineering readout (1.000k,
//           10.00k, 100.0k, 1.000M, 75.00M): 1 Hz to 10 kHz, 10 Hz to
//           100 kHz ...
//   gear 1  the fourth significant digit (never finer than gear 0)
//   gear 2  the third
//   gear 3  the second
//   gear 4  the leading digit: 100, 200 ... 900, 1000, 2000 ...
//
// A step above the finest lands on a multiple of itself, so a spin leaves a
// round number behind (1234 at gear 3 goes to 1300, not 1334).
//
// "Only show frequencies that can actually be generated" (Kevin, 2026-11-23).
// The pin has three generators, and none makes every number on that grid:
//
//   below 10 Hz  a 1 ms timer toggles the pin, so the period is a whole
//                number of milliseconds: 100 ms, 101 ms ... which is 10.0,
//                9.90, 9.80 Hz - from 3.2 Hz up the hundredths outnumber the
//                periods.
//   from 10 Hz   a PWM slice counts clk_sys / divider up to a 16-bit count,
//                both whole numbers. That is far finer than the readout up to
//                about 39 kHz; past it the frequencies thin out, and at the
//                top only clk / 2, / 3, / 4 exist (75, 50, 37.5 MHz on the
//                V5's 150 MHz clock).
//   or           a PIO state machine, for a pin whose pair partner has the
//                slice at another frequency: clk_sys / a whole count again,
//                4 at the least, so its top is 37.5 MHz.
//
// So a request becomes the NEAREST frequency its generator makes
// (pwmFreqActual), every readout shows that, and a detent that would not
// change the readout carries on to the next frequency that does
// (pwmFreqStepReal).

// The range of REQUESTS (setupPWM's own limits). What the top one puts on the
// pin is clk / 2: 75 MHz on a 150 MHz clock.
#define PWM_FREQ_MIN_HZ 0.01f
#define PWM_FREQ_MAX_HZ 62500000.0f
#define PWM_FREQ_TOP_GEAR 4

// The row picker's ramp (Menus.cpp, NODE_ACCEL_*), so the wheel speeds up here
// the way it does when picking a row: a detent inside the first window of the
// last one shifts up a gear, anything slower holds the gear, and a pause past
// the second window - or a reversal - drops back to the finest step.
#define PWM_FREQ_GEAR_UP_MS 100
#define PWM_FREQ_GEAR_RESET_MS 350

static inline int pwmFreqNextGear( int gear, int sameDirection, unsigned long gapMs ) {
    if ( !sameDirection || gapMs > PWM_FREQ_GEAR_RESET_MS ) {
        return 0;
    }
    if ( gapMs < PWM_FREQ_GEAR_UP_MS && gear < PWM_FREQ_TOP_GEAR ) {
        return gear + 1;
    }
    return gear;
}

// One detent. dir > 0 is up. Worked in millihertz so every value on the grid
// is exact (0.29f read back as a double is 0.28999..., which a floor() would
// step to itself).
static inline float pwmFreqStep( float freq, int dir, int gear ) {
    const int64_t kMin = 10;              // 0.01 Hz
    const int64_t kMax = 62500000000LL;   // 62.5 MHz
    int64_t c = (int64_t)( (double)freq * 1000.0 + 0.5 );
    if ( c < kMin ) c = kMin;
    if ( c > kMax ) c = kMax;

    // Going down from a round number the step belongs to the decade below it:
    // 1000 steps to 900, not to 0, and 100 Hz steps to 99.9.
    int64_t ref = ( dir > 0 ) ? c : c - 1;
    if ( ref < kMin ) ref = kMin;

    int64_t top = 1;                      // the leading digit's place
    while ( top * 10 <= ref ) top *= 10;

    // Three digits shown below 1 kHz, four from there.
    int64_t unit = ( ref >= 1000000 ) ? top / 1000 : top / 100;
    if ( unit < 1 ) unit = 1;             // below 0.1 Hz: still thousandths

    int64_t step = unit;
    if ( gear > 0 ) {
        step = top;
        for ( int g = ( gear > PWM_FREQ_TOP_GEAR ? PWM_FREQ_TOP_GEAR : gear );
              g < PWM_FREQ_TOP_GEAR; g++ ) {
            step /= 10;
        }
        if ( step < unit ) step = unit;
    }

    if ( dir > 0 ) {
        c = ( c / step ) * step + step;
    } else {
        c = ( ( c + step - 1 ) / step ) * step - step;
    }
    if ( c < kMin ) c = kMin;
    if ( c > kMax ) c = kMax;
    return (float)( (double)c / 1000.0 );
}

// The readout. Three digits of plain hertz below 1 kHz, then engineering
// notation with four - six characters at most, which is what the editor's
// big font has room for. Every screen formats pwmFreqActual() of the pin's
// request, never the request itself.
static inline void pwmFreqFormat( float freq, char* buf, size_t bufLen ) {
    double f = (double)freq;
    if ( f < 0.9995 ) {
        snprintf( buf, bufLen, "%.3f", f );
    } else if ( f < 9.995 ) {
        snprintf( buf, bufLen, "%.2f", f );
    } else if ( f < 99.95 ) {
        snprintf( buf, bufLen, "%.1f", f );
    } else if ( f < 999.5 ) {
        snprintf( buf, bufLen, "%.0f", f );
    } else {
        char prefix = 'k';
        f /= 1000.0;
        if ( f >= 999.95 ) { // 999.95 kHz rounds to 1000.0k: that is 1.000M
            prefix = 'M';
            f /= 1000.0;
        }
        int decimals = ( f < 9.9995 ) ? 3 : ( f < 99.995 ) ? 2 : 1;
        snprintf( buf, bufLen, "%.*f%c", decimals, f, prefix );
    }
}

// ---- What the pin really does --------------------------------------------

#define PWM_FREQ_SLOW_BELOW_HZ 10.0f // setupPWM hands anything below to the timer

// From 10 Hz a pin is on one of two generators. Its pair's PWM slice, or -
// when the pair partner is running on that slice at a different frequency - a
// PIO state machine of its own (RoutableGpio.cpp, gpioPwmPio*).
#define PWM_GEN_SLICE 0
#define PWM_GEN_PIO 1

// The state machine's program is
//       mov x, isr   side 1     ; high: this cycle + (ISR + 1) in the loop
//   hi: jmp x-- hi
//       mov x, osr   side 0     ; low:  this cycle + (OSR + 1) in the loop
//   lo: jmp x-- lo
// at clk_sys, so a period is a whole number of clock cycles with at least two
// of them high and two low: nothing shorter than 4 (37.5 MHz at 150 MHz).
#define PWM_FREQ_PIO_MIN_COUNT 4u

// Below 10 Hz: the period in whole milliseconds, nearest.
static inline uint32_t pwmFreqSlowPeriodMs( float freq ) {
    if ( !( freq > 0.0f ) ) freq = PWM_FREQ_MIN_HZ;
    double p = 1000.0 / (double)freq + 0.5;
    return ( p < 1.0 ) ? 1 : (uint32_t)p;
}

// The slice: its divider (the smallest whole one that keeps the count inside
// 16 bits) and its count (wrap + 1), nearest. Nearest, not truncated: a
// truncated count puts every frequency on the edge of its own bucket, where
// reading it back from a slot's text can land one count off.
static inline void pwmFreqSliceParams( float freq, uint32_t clkHz, uint32_t* div,
                                       uint32_t* count ) {
    double f = (double)freq, clk = (double)clkHz;
    uint32_t d = (uint32_t)( clk / ( f * 65536.0 ) ) + 1;
    if ( d > 255 ) d = 255;
    double n = clk / ( f * (double)d ) + 0.5;
    uint32_t c = ( n >= 65536.0 ) ? 65536 : (uint32_t)n;
    if ( c < 2 ) c = 2; // a count of 1 is a constant level, not a frequency
    *div = d;
    *count = c;
}

// The state machine: clock cycles per period, nearest.
static inline uint32_t pwmFreqPioCount( float freq, uint32_t clkHz ) {
    double n = (double)clkHz / (double)freq + 0.5;
    if ( n >= 4294967295.0 ) return 4294967295u;
    return ( n < (double)PWM_FREQ_PIO_MIN_COUNT ) ? PWM_FREQ_PIO_MIN_COUNT : (uint32_t)n;
}

// The state machine's duty: clock cycles high out of `count`. 0 and `count`
// are a constant level (the machine is stopped and the pin held); anything
// between is at least two cycles each way, which is what the program can do.
static inline uint32_t pwmFreqPioHighCycles( uint32_t count, float duty ) {
    double h = (double)duty * (double)count + 0.5;
    uint32_t high = ( h <= 0.0 ) ? 0 : ( h >= (double)count ) ? count : (uint32_t)h;
    if ( high == 0 || high >= count ) return high;
    if ( high < 2 ) high = 2;
    if ( high > count - 2 ) high = count - 2;
    return high;
}

// The frequency a request for `request` puts on a pin on generator `gen`.
static inline float pwmFreqActual( float request, uint32_t clkHz, int gen ) {
    if ( request < PWM_FREQ_SLOW_BELOW_HZ ) {
        return (float)( 1000.0 / (double)pwmFreqSlowPeriodMs( request ) );
    }
    if ( gen == PWM_GEN_PIO ) {
        return (float)( (double)clkHz / (double)pwmFreqPioCount( request, clkHz ) );
    }
    uint32_t d, n;
    pwmFreqSliceParams( request, clkHz, &d, &n );
    return (float)( (double)clkHz / ( (double)d * (double)n ) );
}

// Two requests that set a slice up identically - the test for "this pin can
// share its pair partner's running slice without moving it".
static inline int pwmFreqSameSlice( float a, float b, uint32_t clkHz ) {
    if ( a < PWM_FREQ_SLOW_BELOW_HZ || b < PWM_FREQ_SLOW_BELOW_HZ ) return 0;
    uint32_t da, na, db, nb;
    pwmFreqSliceParams( a, clkHz, &da, &na );
    pwmFreqSliceParams( b, clkHz, &db, &nb );
    return da == db && na == nb;
}

// The next frequency the same generator makes: one millisecond, or one count.
static inline float pwmFreqNeighbor( float request, int dir, uint32_t clkHz, int gen ) {
    if ( request < PWM_FREQ_SLOW_BELOW_HZ ) {
        uint32_t p = pwmFreqSlowPeriodMs( request );
        if ( dir < 0 ) p++;
        else if ( p > 1 ) p--;
        return (float)( 1000.0 / (double)p );
    }
    if ( gen == PWM_GEN_PIO ) {
        uint32_t n = pwmFreqPioCount( request, clkHz );
        // 75 or 50 MHz (a pin leaving its partner's slice for a state
        // machine) is above this generator's top: the next one down is the
        // top itself, not the count after it.
        int aboveTop = (double)clkHz / (double)n < (double)request * 0.99999;
        if ( dir < 0 ) n += aboveTop ? 0 : 1;
        else if ( n > PWM_FREQ_PIO_MIN_COUNT ) n--;
        return (float)( (double)clkHz / (double)n );
    }
    uint32_t d, n;
    pwmFreqSliceParams( request, clkHz, &d, &n );
    if ( dir < 0 ) n++;
    else if ( n > 2 ) n--;
    return (float)( (double)clkHz / ( (double)d * (double)n ) );
}

// One detent of the wheel over what the pin can really make, from the
// frequency on the screen. Returns the REQUEST to make next: the gear's digit
// step or the generator's next frequency, whichever is further, and on again
// while the readout has not moved (99.96 reads "100", and so does 100.0).
// Returns 0 when there is nowhere to go.
//
// `gen` is the generator a frequency of 10 Hz or more will run on once it is
// asked for (the timer's range below is the same for every pin).
//
// `pinned` is for a pin that cannot have a generator of its own: the request
// its pair partner is running on their shared slice, or 0. A pinned pin has
// the timer's range and exactly one frequency above it, the partner's.
//
// Requests come back on the millihertz grid, which is what a slot's
// three-decimal text holds exactly - except a pinned one, which is the
// partner's own number so the slice is set up with what it already has.
static inline float pwmFreqStepFrom( float shown, int dir, int gear, uint32_t clkHz,
                                     int gen, float pinned ) {
    char was[ 16 ], now[ 16 ];
    pwmFreqFormat( shown, was, sizeof( was ) );
    float cur = shown, last = shown;
    for ( int tries = 0; tries < 8; tries++ ) {
        float grid = pwmFreqStep( cur, dir, gear );
        float real = pwmFreqNeighbor( cur, dir, clkHz, gen );
        float t = ( dir > 0 ) ? ( grid > real ? grid : real )
                              : ( grid < real ? grid : real );
        if ( pinned > 0.0f && t >= PWM_FREQ_SLOW_BELOW_HZ ) {
            t = ( dir > 0 ) ? pinned : 9.99f; // 9.99 is the timer's 100 ms
        } else {
            if ( t < PWM_FREQ_MIN_HZ ) t = PWM_FREQ_MIN_HZ;
            if ( t > PWM_FREQ_MAX_HZ ) t = PWM_FREQ_MAX_HZ;
            t = (float)( (double)(int64_t)( (double)t * 1000.0 + 0.5 ) / 1000.0 );
        }
        float a = pwmFreqActual( t, clkHz, gen );
        if ( dir < 0 && t >= PWM_FREQ_SLOW_BELOW_HZ && a >= last ) {
            // A lower request, the same frequency: the slice's floor, its
            // largest divider and count. On a clock past 167 MHz that floor
            // sits above 10 Hz (11.97 Hz at 200 MHz) and nothing exists
            // between it and the timer's 100 ms, so step across.
            t = 9.99f;
            a = pwmFreqActual( t, clkHz, gen );
        }
        last = a;
        pwmFreqFormat( a, now, sizeof( now ) );
        if ( strcmp( was, now ) != 0 && ( dir > 0 ? a > shown : a < shown ) ) {
            return t;
        }
        cur = t;
    }
    return 0.0f;
}

// The same, from a request: returns `request` itself when there is nowhere
// to go.
static inline float pwmFreqStepReal( float request, int dir, int gear,
                                     uint32_t clkHz, int gen, float pinned ) {
    float next = pwmFreqStepFrom( pwmFreqActual( request, clkHz, gen ), dir, gear,
                                  clkHz, gen, pinned );
    return ( next > 0.0f ) ? next : request;
}

// A frequency as someone types it: "440", "0.5", "44.1k", "1M", "2.5 khz".
// Digits with at most one point, then an optional k or M (either case - a
// millihertz is below the range, so m can only mean mega) and an optional
// "hz". Returns 1 with the value in hertz, or 0 for anything else, zero
// included. The range is the caller's to enforce.
static inline int pwmFreqParse( const char* text, float* hzOut ) {
    const char* p = text;
    while ( *p == ' ' ) p++;
    double value = 0.0, scale = 1.0;
    int digits = 0, seenPoint = 0;
    for ( ;; p++ ) {
        if ( *p >= '0' && *p <= '9' ) {
            digits++;
            if ( seenPoint ) {
                scale /= 10.0;
                value += ( *p - '0' ) * scale;
            } else {
                value = value * 10.0 + ( *p - '0' );
            }
        } else if ( *p == '.' && !seenPoint ) {
            seenPoint = 1;
        } else {
            break;
        }
    }
    if ( digits == 0 ) return 0;
    while ( *p == ' ' ) p++;
    if ( *p == 'k' || *p == 'K' ) {
        value *= 1000.0;
        p++;
    } else if ( *p == 'm' || *p == 'M' ) {
        value *= 1000000.0;
        p++;
    }
    if ( ( p[ 0 ] == 'h' || p[ 0 ] == 'H' ) && ( p[ 1 ] == 'z' || p[ 1 ] == 'Z' ) ) p += 2;
    while ( *p == ' ' ) p++;
    if ( *p != '\0' || value <= 0.0 ) return 0;
    *hzOut = (float)value;
    return 1;
}

#endif // PWMFREQSTEP_H

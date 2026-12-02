// Host-side self-check for the GPIO PWM frequency editor's step law. It
// includes the firmware's own header, so there is nothing to keep in sync.
//
// Run (from the repo root):
//   cc -o /tmp/pwm_freq_step_check test/test_pwm_freq_step/pwm_freq_step_check.c -lm && /tmp/pwm_freq_step_check
//
// The contract: a slow detent moves the readout by one in its last place
// (thousandths below 1 Hz, hundredths below 10, tenths below 100, whole hertz
// to 999, then the fourth digit of the engineering readout), a spin reaches
// the top from the 10 Hz default in a few turns of the wheel, nothing ever
// leaves the range or sticks, and a typed frequency parses. On top of that
// grid: every frequency a detent lands on is one the pin really makes, as
// shown, and a pin whose pair partner is running never leaves the timer's
// range except onto the partner's own frequency.

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../../src/hardwarestuff/PwmFreqStep.h"

static int near( float a, double b ) { return fabs( (double)a - b ) <= b * 1e-6 + 1e-9; }

int main( void ) {
    char a[ 16 ], b[ 16 ];

    // Gear 0 around the unit boundaries, both ways: three digits below 1 kHz.
    assert( near( pwmFreqStep( 10.0f, +1, 0 ), 10.1 ) );
    assert( near( pwmFreqStep( 10.0f, -1, 0 ), 9.99 ) );
    assert( near( pwmFreqStep( 9.99f, +1, 0 ), 10.0 ) );
    assert( near( pwmFreqStep( 35.0f, +1, 0 ), 35.1 ) );
    assert( near( pwmFreqStep( 35.0f, -1, 0 ), 34.9 ) );
    assert( near( pwmFreqStep( 99.9f, +1, 0 ), 100.0 ) );
    assert( near( pwmFreqStep( 100.0f, +1, 0 ), 101.0 ) );
    assert( near( pwmFreqStep( 100.0f, -1, 0 ), 99.9 ) );
    assert( near( pwmFreqStep( 1.0f, +1, 0 ), 1.01 ) );
    assert( near( pwmFreqStep( 1.0f, -1, 0 ), 0.999 ) );
    assert( near( pwmFreqStep( 0.999f, +1, 0 ), 1.0 ) );
    assert( near( pwmFreqStep( 0.1f, -1, 0 ), 0.099 ) );
    assert( near( pwmFreqStep( 0.011f, -1, 0 ), 0.01 ) );
    assert( near( pwmFreqStep( 0.29f, +1, 0 ), 0.291 ) ); // the float that floor() sticks on
    // 1 kHz up the step is the readout's fourth digit: 1 Hz to 10 kHz, 10 Hz
    // to 100 kHz, 100 Hz to 1 MHz ...
    assert( near( pwmFreqStep( 999.0f, +1, 0 ), 1000.0 ) );
    assert( near( pwmFreqStep( 1000.0f, +1, 0 ), 1001.0 ) );
    assert( near( pwmFreqStep( 1000.0f, -1, 0 ), 999.0 ) );
    assert( near( pwmFreqStep( 9999.0f, +1, 0 ), 10000.0 ) );
    assert( near( pwmFreqStep( 10000.0f, +1, 0 ), 10010.0 ) );
    assert( near( pwmFreqStep( 10000.0f, -1, 0 ), 9999.0 ) );
    assert( near( pwmFreqStep( 100000.0f, +1, 0 ), 100100.0 ) );
    assert( near( pwmFreqStep( 100000.0f, -1, 0 ), 99990.0 ) );
    // A value the readout cannot show in full (the digit editor's 32768,
    // 32.77k) snaps onto the grid at the first detent.
    assert( near( pwmFreqStep( 32768.0f, +1, 0 ), 32770.0 ) );
    assert( near( pwmFreqStep( 32768.0f, -1, 0 ), 32760.0 ) );

    // The clamps hold in every gear.
    for ( int g = 0; g <= PWM_FREQ_TOP_GEAR; g++ ) {
        assert( near( pwmFreqStep( PWM_FREQ_MAX_HZ, +1, g ), 62500000.0 ) );
        assert( near( pwmFreqStep( PWM_FREQ_MIN_HZ, -1, g ), 0.01 ) );
    }

    // Top gear walks the leading digit and crosses decades cleanly both ways.
    assert( near( pwmFreqStep( 10.0f, +1, 4 ), 20.0 ) );
    assert( near( pwmFreqStep( 90.0f, +1, 4 ), 100.0 ) );
    assert( near( pwmFreqStep( 100.0f, +1, 4 ), 200.0 ) );
    assert( near( pwmFreqStep( 1000.0f, -1, 4 ), 900.0 ) );
    assert( near( pwmFreqStep( 60000000.0f, +1, 4 ), 62500000.0 ) );
    assert( near( pwmFreqStep( 62500000.0f, -1, 4 ), 60000000.0 ) );
    // A coarse step lands on a multiple of itself, from anywhere.
    assert( near( pwmFreqStep( 1234.0f, +1, 3 ), 1300.0 ) );
    assert( near( pwmFreqStep( 1234.0f, -1, 3 ), 1200.0 ) );
    assert( near( pwmFreqStep( 1234.0f, +1, 4 ), 2000.0 ) );
    // An off-grid value (MicroPython can set 440.37) snaps on the first step.
    assert( near( pwmFreqStep( 440.37f, +1, 0 ), 441.0 ) );
    assert( near( pwmFreqStep( 440.37f, -1, 0 ), 440.0 ) );

    // Gear 0, the whole range: strictly monotonic, whole hertz from 30 up,
    // the readout changes on every single detent, and stepping back down
    // returns to where it came from.
    {
        float f = PWM_FREQ_MIN_HZ;
        long steps = 0;
        while ( f < PWM_FREQ_MAX_HZ ) {
            float up = pwmFreqStep( f, +1, 0 );
            assert( up > f );
            assert( near( pwmFreqStep( up, -1, 0 ), (double)f ) );
            if ( up >= 100.0f ) assert( up == floorf( up ) );
            pwmFreqFormat( f, a, sizeof( a ) );
            pwmFreqFormat( up, b, sizeof( b ) );
            assert( strcmp( a, b ) != 0 );
            assert( strlen( b ) <= 6 ); // "100.0k", "62.50M": the option row's budget
            f = up;
            steps++;
        }
        printf( "gear 0: %ld detents from 0.01 Hz to 62.5 MHz\n", steps );
    }

    // Every gear from every decade: moves, stays in range, stays whole.
    for ( int g = 0; g <= PWM_FREQ_TOP_GEAR; g++ ) {
        for ( double start = 0.01; start <= 62500000.0; start *= 1.37 ) {
            float f = (float)start;
            float up = pwmFreqStep( f, +1, g ), down = pwmFreqStep( f, -1, g );
            assert( up > f || near( up, 62500000.0 ) );
            assert( down < f || near( down, 0.01 ) );
            assert( up <= PWM_FREQ_MAX_HZ && down >= PWM_FREQ_MIN_HZ - 1e-6f );
            if ( up >= 100.0f ) assert( up == floorf( up ) );
            if ( down >= 100.0f ) assert( down == floorf( down ) );
        }
    }

    // The spin: detents 20 ms apart from the 10 Hz default. The ramp reaches
    // top gear in four detents and the whole range in well under a hundred.
    {
        float f = 10.0f;
        int gear = 0, detents = 0;
        while ( f < PWM_FREQ_MAX_HZ ) {
            f = pwmFreqStep( f, +1, gear );
            gear = pwmFreqNextGear( gear, 1, 20 );
            detents++;
            assert( detents < 1000 );
        }
        printf( "spin: %d detents from 10 Hz to 62.5 MHz\n", detents );
        assert( detents <= 80 );
    }

    // The ramp itself: quick detents shift up, a steady turn holds the gear,
    // a pause or a reversal drops to the finest step.
    assert( pwmFreqNextGear( 0, 1, 50 ) == 1 );
    assert( pwmFreqNextGear( 4, 1, 50 ) == 4 );
    assert( pwmFreqNextGear( 3, 1, 200 ) == 3 );
    assert( pwmFreqNextGear( 3, 1, 400 ) == 0 );
    assert( pwmFreqNextGear( 3, 0, 50 ) == 0 );

    // The readout's bands.
    pwmFreqFormat( 0.01f, a, sizeof( a ) );       assert( strcmp( a, "0.010" ) == 0 );
    pwmFreqFormat( 0.5f, a, sizeof( a ) );        assert( strcmp( a, "0.500" ) == 0 );
    pwmFreqFormat( 0.999f, a, sizeof( a ) );      assert( strcmp( a, "0.999" ) == 0 );
    pwmFreqFormat( 1.0f, a, sizeof( a ) );        assert( strcmp( a, "1.00" ) == 0 );
    pwmFreqFormat( 9.99f, a, sizeof( a ) );       assert( strcmp( a, "9.99" ) == 0 );
    pwmFreqFormat( 10.0f, a, sizeof( a ) );       assert( strcmp( a, "10.0" ) == 0 );
    pwmFreqFormat( 35.0f, a, sizeof( a ) );       assert( strcmp( a, "35.0" ) == 0 );
    pwmFreqFormat( 99.9f, a, sizeof( a ) );       assert( strcmp( a, "99.9" ) == 0 );
    pwmFreqFormat( 100.0f, a, sizeof( a ) );      assert( strcmp( a, "100" ) == 0 );
    pwmFreqFormat( 440.0f, a, sizeof( a ) );      assert( strcmp( a, "440" ) == 0 );
    pwmFreqFormat( 999.0f, a, sizeof( a ) );      assert( strcmp( a, "999" ) == 0 );
    pwmFreqFormat( 1000.0f, a, sizeof( a ) );     assert( strcmp( a, "1.000k" ) == 0 );
    pwmFreqFormat( 9999.0f, a, sizeof( a ) );     assert( strcmp( a, "9.999k" ) == 0 );
    pwmFreqFormat( 10000.0f, a, sizeof( a ) );    assert( strcmp( a, "10.00k" ) == 0 );
    pwmFreqFormat( 32768.0f, a, sizeof( a ) );    assert( strcmp( a, "32.77k" ) == 0 );
    pwmFreqFormat( 44100.0f, a, sizeof( a ) );    assert( strcmp( a, "44.10k" ) == 0 );
    pwmFreqFormat( 100000.0f, a, sizeof( a ) );   assert( strcmp( a, "100.0k" ) == 0 );
    pwmFreqFormat( 999900.0f, a, sizeof( a ) );   assert( strcmp( a, "999.9k" ) == 0 );
    pwmFreqFormat( 999960.0f, a, sizeof( a ) );   assert( strcmp( a, "1.000M" ) == 0 ); // never "1000.0k"
    pwmFreqFormat( 1000000.0f, a, sizeof( a ) );  assert( strcmp( a, "1.000M" ) == 0 );
    pwmFreqFormat( 62500000.0f, a, sizeof( a ) ); assert( strcmp( a, "62.50M" ) == 0 );

    // A frequency typed on the terminal.
    {
        static const struct { const char* text; double hz; } kGood[] = {
            { "440", 440.0 },       { "0.5", 0.5 },         { ".5", 0.5 },
            { "44.1k", 44100.0 },   { "44.1K", 44100.0 },   { "1M", 1e6 },
            { "1m", 1e6 },          { "62.5MHz", 62.5e6 },  { "2.5 khz", 2500.0 },
            { "32768", 32768.0 },   { " 10 ", 10.0 },       { "100hz", 100.0 },
            { "5.", 5.0 },
        };
        static const char* kBad[] = { "", " ", "k", ".", "1.2.3", "12x", "0", "0.0",
                                      "1kk", "-5", "1e3", "hz", "10 20" };
        float hz;
        for ( size_t i = 0; i < sizeof( kGood ) / sizeof( kGood[ 0 ] ); i++ ) {
            hz = -1.0f;
            assert( pwmFreqParse( kGood[ i ].text, &hz ) == 1 );
            assert( near( hz, kGood[ i ].hz ) );
        }
        for ( size_t i = 0; i < sizeof( kBad ) / sizeof( kBad[ 0 ] ); i++ ) {
            hz = -1.0f;
            assert( pwmFreqParse( kBad[ i ], &hz ) == 0 );
            assert( hz == -1.0f ); // a refused line writes nothing
        }
    }


    // ---- What the pin really does (150 MHz, the V5's clk_sys) -------------
    {
        const uint32_t kClk = 150000000u;
        uint32_t d, n;

        // The timer: whole milliseconds, nearest.
        assert( pwmFreqSlowPeriodMs( 9.99f ) == 100 );
        assert( pwmFreqSlowPeriodMs( 9.95f ) == 101 );
        assert( pwmFreqSlowPeriodMs( 0.123f ) == 8130 );
        assert( pwmFreqSlowPeriodMs( 0.01f ) == 100000 );
        assert( near( pwmFreqActual( 9.99f, kClk, PWM_GEN_SLICE ), 10.0 ) );
        assert( near( pwmFreqActual( 9.93f, kClk, PWM_GEN_SLICE ), 1000.0 / 101.0 ) );
        // The slice: whole divider, whole count, nearest.
        pwmFreqSliceParams( 10.0f, kClk, &d, &n );     assert( d == 229 && n == 65502 );
        pwmFreqSliceParams( 1000.0f, kClk, &d, &n );   assert( d == 3 && n == 50000 );
        pwmFreqSliceParams( 32768.0f, kClk, &d, &n );  assert( d == 1 && n == 4578 );
        pwmFreqSliceParams( 1000000.0f, kClk, &d, &n ); assert( d == 1 && n == 150 );
        assert( near( pwmFreqActual( 1000.0f, kClk, PWM_GEN_SLICE ), 1000.0 ) );
        assert( near( pwmFreqActual( 440.0f, kClk, PWM_GEN_SLICE ), 150e6 / ( 6.0 * 56818.0 ) ) );
        // The top of the range is clk / 2, / 3, / 4: what "62.5 MHz" always
        // put on the pin was 75.
        assert( near( pwmFreqActual( 62500000.0f, kClk, PWM_GEN_SLICE ), 75e6 ) );
        assert( near( pwmFreqActual( 50000000.0f, kClk, PWM_GEN_SLICE ), 50e6 ) );
        assert( near( pwmFreqActual( 40000000.0f, kClk, PWM_GEN_SLICE ), 37.5e6 ) );
        pwmFreqFormat( pwmFreqActual( 62500000.0f, kClk, PWM_GEN_SLICE ), a, sizeof( a ) );
        assert( strcmp( a, "75.00M" ) == 0 );
        // A different clock is a different set (nothing is hard-coded).
        assert( near( pwmFreqActual( 62500000.0f, 125000000u, PWM_GEN_SLICE ), 62.5e6 ) );

        // Every gear, the whole range, both ways - and on other clocks too
        // (the firmware reads clk_sys; nothing below may assume 150 MHz).
        // Each detent changes the readout, moves the way it was turned,
        // lands on a request the pin makes exactly as shown, and that
        // request survives a slot's three-decimal text. The walk ends at
        // both ends instead of sticking anywhere in between.
        static const uint32_t kClocks[] = { 150000000u, 125000000u, 133000000u, 200000000u };
        for ( size_t k = 0; k < sizeof( kClocks ) / sizeof( kClocks[ 0 ] ); k++ ) {
            const uint32_t clk = kClocks[ k ];
          for ( int gen = PWM_GEN_SLICE; gen <= PWM_GEN_PIO; gen++ ) {
            char top[ 16 ];
            pwmFreqFormat( pwmFreqActual( PWM_FREQ_MAX_HZ, clk, gen ), top, sizeof( top ) );
            for ( int g = 0; g <= PWM_FREQ_TOP_GEAR; g++ ) {
                for ( int dir = +1; dir >= -1; dir -= 2 ) {
                    float req = ( dir > 0 ) ? PWM_FREQ_MIN_HZ : PWM_FREQ_MAX_HZ;
                    long steps = 0;
                    for ( ;; ) {
                        float next = pwmFreqStepReal( req, dir, g, clk, gen, 0.0f );
                        if ( next == req ) break;
                        float was = pwmFreqActual( req, clk, gen );
                        float now = pwmFreqActual( next, clk, gen );
                        assert( dir > 0 ? now > was : now < was );
                        pwmFreqFormat( was, a, sizeof( a ) );
                        pwmFreqFormat( now, b, sizeof( b ) );
                        assert( strcmp( a, b ) != 0 );
                        assert( strlen( b ) <= 6 );
                        // Realising what is shown changes nothing (the one
                        // number that is not its own request is the timer's
                        // 100 ms, 10.0 Hz, which is asked for as 9.99) ...
                        if ( !( next < PWM_FREQ_SLOW_BELOW_HZ && now >= PWM_FREQ_SLOW_BELOW_HZ ) )
                            assert( pwmFreqActual( now, clk, gen ) == now );
                        // ... and neither does the slot file.
                        char text[ 32 ];
                        snprintf( text, sizeof( text ), "%.3f", (double)next );
                        assert( pwmFreqActual( strtof( text, NULL ), clk, gen ) == now );
                        // A pin handed back from its state machine to the
                        // slice keeps its readout (the slice cannot make the
                        // state machine's count only below its own floor).
                        if ( gen == PWM_GEN_PIO && next >= PWM_FREQ_SLOW_BELOW_HZ ) {
                            char onSlice[ 16 ];
                            pwmFreqFormat( pwmFreqActual( next, clk, PWM_GEN_SLICE ), onSlice,
                                           sizeof( onSlice ) );
                            if ( pwmFreqActual( next, clk, PWM_GEN_SLICE ) <= next * 1.001f )
                                assert( strcmp( onSlice, b ) == 0 );
                        }
                        req = next;
                        steps++;
                        assert( steps < 200000 );
                    }
                    pwmFreqFormat( pwmFreqActual( req, clk, gen ), a, sizeof( a ) );
                    assert( strcmp( a, dir > 0 ? top : "0.010" ) == 0 );
                    if ( g == 0 && dir > 0 )
                        printf( "real, gear 0, %u MHz clock, %s: %ld detents from 0.01 Hz to %s\n",
                                (unsigned)( clk / 1000000u ),
                                gen == PWM_GEN_PIO ? "state machine" : "slice", steps, top );
                }
            }
          }
        }

        // The state machine: whole clock cycles, four at the least, and a
        // duty that is whole cycles too - two each way, or a constant level.
        assert( pwmFreqPioCount( 1000000.0f, kClk ) == 150 );
        assert( pwmFreqPioCount( 440.0f, kClk ) == 340909 );
        assert( pwmFreqPioCount( 10.0f, kClk ) == 15000000 );
        assert( pwmFreqPioCount( 62500000.0f, kClk ) == 4 );
        assert( near( pwmFreqActual( 62500000.0f, kClk, PWM_GEN_PIO ), 37.5e6 ) );
        assert( near( pwmFreqActual( 440.0f, kClk, PWM_GEN_PIO ), 150e6 / 340909.0 ) );
        assert( near( pwmFreqActual( 9.93f, kClk, PWM_GEN_PIO ), 1000.0 / 101.0 ) ); // the timer, whatever the generator
        assert( pwmFreqPioHighCycles( 150, 0.5f ) == 75 );
        assert( pwmFreqPioHighCycles( 150, 0.0f ) == 0 );
        assert( pwmFreqPioHighCycles( 150, 1.0f ) == 150 );
        assert( pwmFreqPioHighCycles( 150, 0.005f ) == 2 );   // 0.75 of a cycle: the least it can do
        assert( pwmFreqPioHighCycles( 150, 0.995f ) == 148 );
        assert( pwmFreqPioHighCycles( 4, 0.5f ) == 2 );
        assert( pwmFreqPioHighCycles( 4, 0.25f ) == 2 );
        assert( pwmFreqPioHighCycles( 4, 0.9f ) == 4 );
        for ( uint32_t c = 4; c < 4000; c += 7 )
            for ( int pct = 0; pct <= 100; pct++ ) {
                uint32_t h = pwmFreqPioHighCycles( c, (float)pct / 100.0f );
                assert( h == 0 || h == c || ( h >= 2 && h <= c - 2 ) );
            }
        // A pin leaving the slice at 75 or 50 MHz for a state machine steps
        // down onto the machine's top, not past it.
        assert( near( pwmFreqActual( pwmFreqStepFrom( 75e6f, -1, 0, kClk, PWM_GEN_PIO, 0.0f ),
                                     kClk, PWM_GEN_PIO ), 37.5e6 ) );
        assert( near( pwmFreqActual( pwmFreqStepFrom( 50e6f, -1, 0, kClk, PWM_GEN_PIO, 0.0f ),
                                     kClk, PWM_GEN_PIO ), 37.5e6 ) );
        assert( pwmFreqStepFrom( 37.5e6f, +1, 0, kClk, PWM_GEN_PIO, 0.0f ) == 0.0f ); // its top
        // A request below 10 Hz never matches a slice.
        assert( !pwmFreqSameSlice( 9.0f, 9.0f, kClk ) );
        assert( pwmFreqSameSlice( 440.0f, 440.0005f, kClk ) );

        // The timer's own steps, down from 10 Hz, and the slice's at the top.
        {
            static const char* kDown[] = { "9.90", "9.80", "9.71", "9.62", "9.52" };
            float req = 10.0f;
            for ( size_t i = 0; i < 5; i++ ) {
                req = pwmFreqStepReal( req, -1, 0, kClk, PWM_GEN_SLICE, 0.0f );
                pwmFreqFormat( pwmFreqActual( req, kClk, PWM_GEN_SLICE ), a, sizeof( a ) );
                assert( strcmp( a, kDown[ i ] ) == 0 );
            }
            static const char* kTop[] = { "30.00M", "37.50M", "50.00M", "75.00M" };
            req = 25000000.0f;
            for ( size_t i = 0; i < 4; i++ ) {
                req = pwmFreqStepReal( req, +1, 0, kClk, PWM_GEN_SLICE, 0.0f );
                pwmFreqFormat( pwmFreqActual( req, kClk, PWM_GEN_SLICE ), a, sizeof( a ) );
                assert( strcmp( a, kTop[ i ] ) == 0 );
            }
            // Where the readout is the finer of the two, a detent is one count.
            req = 100000.0f;
            req = pwmFreqStepReal( req, +1, 0, kClk, PWM_GEN_SLICE, 0.0f );
            assert( near( pwmFreqActual( req, kClk, PWM_GEN_SLICE ), 150e6 / 1499.0 ) );
            // Where the pin is, a detent is still the readout's last digit.
            req = pwmFreqStepReal( 440.0f, +1, 0, kClk, PWM_GEN_SLICE, 0.0f );
            assert( near( req, 441.0 ) );
            req = pwmFreqStepReal( 1234.0f, +1, 3, kClk, PWM_GEN_SLICE, 0.0f );
            assert( near( req, 1300.0 ) );
        }

        // The spin, on real frequencies.
        {
            float req = 10.0f;
            int gear = 0, detents = 0;
            for ( ;; ) {
                float next = pwmFreqStepReal( req, +1, gear, kClk, PWM_GEN_SLICE, 0.0f );
                if ( next == req ) break;
                req = next;
                gear = pwmFreqNextGear( gear, 1, 20 );
                detents++;
                assert( detents < 1000 );
            }
            printf( "real spin: %d detents from 10 Hz to 75 MHz\n", detents );
            assert( detents <= 80 );
        }

        // A pin whose pair partner holds the slice at 35 Hz: the timer's
        // range and the partner's own request, nothing else.
        {
            const float kTheirs = 35.0f;
            float req = pwmFreqStepReal( 9.8f, +1, 0, kClk, PWM_GEN_SLICE, kTheirs );      // 9.80 -> 9.90
            assert( near( pwmFreqActual( req, kClk, PWM_GEN_SLICE ), 1000.0 / 101.0 ) );
            req = pwmFreqStepReal( req, +1, 0, kClk, PWM_GEN_SLICE, kTheirs );             // -> the partner's
            assert( req == kTheirs );
            assert( pwmFreqSameSlice( req, kTheirs, kClk ) );
            for ( int g = 0; g <= PWM_FREQ_TOP_GEAR; g++ )
                assert( pwmFreqStepReal( kTheirs, +1, g, kClk, PWM_GEN_SLICE, kTheirs ) == kTheirs ); // nowhere above it
            req = pwmFreqStepReal( kTheirs, -1, 0, kClk, PWM_GEN_SLICE, kTheirs );         // -> the timer's 100 ms
            assert( req < PWM_FREQ_SLOW_BELOW_HZ && near( pwmFreqActual( req, kClk, PWM_GEN_SLICE ), 10.0 ) );
            req = pwmFreqStepReal( req, -1, 0, kClk, PWM_GEN_SLICE, kTheirs );
            assert( near( pwmFreqActual( req, kClk, PWM_GEN_SLICE ), 1000.0 / 101.0 ) );
            // A spin up from the bottom stops on the partner's request, in
            // every gear, never between.
            for ( int g = 0; g <= PWM_FREQ_TOP_GEAR; g++ ) {
                req = 0.5f;
                for ( int i = 0; i < 5000; i++ ) {
                    float next = pwmFreqStepReal( req, +1, g, kClk, PWM_GEN_SLICE, kTheirs );
                    if ( next == req ) break;
                    assert( next < PWM_FREQ_SLOW_BELOW_HZ || next == kTheirs );
                    req = next;
                }
                assert( req == kTheirs );
            }
            assert( !pwmFreqSameSlice( 440.0f, kTheirs, kClk ) );
        }
    }

    printf( "pwm_freq_step_check: OK\n" );
    return 0;
}

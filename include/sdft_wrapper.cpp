#include "sliding_dft.hpp"
#include <complex>
#include <cmath>

// Ensure M_PI is defined across all compilers
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

extern "C"
{
    static SlidingDFT<float, 512> dft;

    static float magnitudes[256];
    static float max_magnitude = 0.0f;
    static float max_magnitude_freq = 50.0f; // Default starting frequency
    
    // Alpha filter constant for frequency tracking (0.01 means slow and smooth tracking)
    static const float FREQ_ALPHA = 0.02f; 

    // Biquad States
    static float Q = 1.0f;
    static float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
    static float a1 = 0.0f, a2 = 0.0f;
    static float x1 = 0.0f, x2 = 0.0f;  // x[n-1], x[n-2]
    static float y_1 = 0.0f, y_2 = 0.0f; // y[n-1], y[n-2]

    float update_dft(float AccX)
    {
        // 1. Update the SDFT
        dft.update(AccX);

        // 2. Find the raw peak bin, IGNORING gravity/DC by starting at 50 Hz
        max_magnitude = 0.0f;
        
        // Calculate which bin corresponds to 50 Hz 
        // 50 / (1000 / 512) = 25.6. We start at bin 25.
        int min_bin = (int)(50.0f / (1000.0f / 512.0f));
        int peak_bin = min_bin; // Default to 50 Hz if nothing else is found

        // Start the loop at min_bin instead of 0
        for (int k = min_bin; k <= 255; k++)
        {
            float mag = std::abs(dft.dft[k]);
            if (mag > max_magnitude)
            {
                max_magnitude = mag;
                peak_bin = k;
            }
        }

        // 3. Map raw bin to true Hz
        float raw_peak_freq = (float)peak_bin * (1000.0f / 512.0f);

        // 4. Smooth the center frequency so it doesn't teleport!
        max_magnitude_freq = (FREQ_ALPHA * raw_peak_freq) + ((1.0f - FREQ_ALPHA) * max_magnitude_freq);

        // 5. Calculate the Biquad Notch Filter coefficients based on the SMOOTHED frequency
        float omega0 = 2.0f * M_PI * (max_magnitude_freq / 1000.0f);
        float alpha = std::sin(omega0) / (2.0f * Q);
        float cos_w0 = std::cos(omega0);
        float a0_raw = 1.0f + alpha;

        b0 = 1.0f / a0_raw;
        b1 = (-2.0f * cos_w0) / a0_raw;
        b2 = 1.0f / a0_raw;
        a1 = (-2.0f * cos_w0) / a0_raw;
        a2 = (1.0f - alpha) / a0_raw;

        // 6. Execute Difference Equation
        float filteredX = (b0 * AccX) + (b1 * x1) + (b2 * x2) - (a1 * y_1) - (a2 * y_2);

        // 7. Shift state memory
        x2 = x1;
        x1 = AccX;
        y_2 = y_1;
        y_1 = filteredX;

        return filteredX;
    }

    float *get_magnitudes()
    {
        for (int k = 0; k <= 255; k++)
        {
            magnitudes[k] = std::abs(dft.dft[k]);
        }
        return magnitudes;
    }

    float get_peak_frequency() {
        return max_magnitude_freq;
    }
}
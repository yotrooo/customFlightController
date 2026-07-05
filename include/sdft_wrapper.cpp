#include "sliding_dft.hpp"
#include <complex>
#include <cmath>

extern "C" {
    // Instantiate the exact same 512-bin SDFT
    static SlidingDFT<float, 512> dft;
    
    // Variables for the Alpha-Mean filter
    static float accX_mean = 0.0f;
    static const float ALPHA = 0.005f; 
    
    // Array to hold bins 0 to 255 for Python to read
    static float magnitudes[256];

    // Python will pass the raw AccX float here
    void update_dft(float AccX) {
        // Continuously find the slow-moving average (gravity/tilt)
        //accX_mean = (ALPHA * AccX) + ((1.0f - ALPHA) * accX_mean);
        
        // Subtract the average from the raw reading to get ONLY the vibrations
        //float accX_vibrations = AccX - accX_mean;

        // Feed the CLEAN vibration data into the SDFT (Fixing the bug!)
        dft.update(AccX);
    }

    // Python calls this to grab the spectrum graph
    float* get_magnitudes() {
        for (int k = 0; k <= 255; k++) {
            magnitudes[k] = std::abs(dft.dft[k]);
        }
        return magnitudes;
    }
}
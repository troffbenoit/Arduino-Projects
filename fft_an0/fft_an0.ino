/******************************************************************************
 * Project : ADC0 FFT Frequency Analyzer
 * Board   : Arduino Uno / Adafruit Metro 328
 *
 * Purpose:
 *   Samples analog input A0 at a nominal sampling rate of 1000 samples
 *   per second, removes the DC offset, applies a Hamming window, performs
 *   an FFT, and reports the strongest detected frequency.
 *
 * Library Required:
 *   arduinoFFT by Enrique Condes
 *
 * Tested API Style:
 *   arduinoFFT version 2.x
 *
 * Important Electrical Requirements:
 *   1. The Arduino analog input must remain between 0 V and the analog
 *      reference voltage, normally 5 V on an Arduino Uno.
 *
 *   2. Do not connect a bipolar AC waveform directly to A0. A signal that
 *      goes below ground can damage the microcontroller.
 *
 *   3. External signal generators must share a common ground with the
 *      Arduino.
 *
 *   4. A floating analog input often detects approximately 60 Hz mains
 *      interference because the input wire behaves like an antenna.
 *
 * FFT Characteristics:
 *   Sample count        : 128 samples
 *   Sample rate         : 1000 Hz
 *   Bin width           : 1000 / 128 = 7.8125 Hz
 *   Nyquist frequency   : 500 Hz
 *   Collection time     : Approximately 128 milliseconds
 *
 * NASA/JPL Power-of-Ten-Inspired Rules:
 *   - No recursion.
 *   - No dynamic memory allocation.
 *   - All loops have explicit upper bounds.
 *   - Functions perform one focused operation.
 *   - Calculated values are checked before use.
 *   - Constants are used instead of unexplained numeric literals.
 *   - Timing calculations use rollover-safe unsigned arithmetic.
 *   - Invalid and low-signal conditions are handled explicitly.
 *   - Global storage is statically allocated at compile time.
 *   - Code is written to remain understandable and reviewable.
 ******************************************************************************/

#include <Arduino.h>
#include <arduinoFFT.h>
#include <math.h>

/*===========================================================================
 * Configuration Constants
 *===========================================================================*/

/*
 * Serial communication speed.
 *
 * 115200 baud is fast enough to print the report without causing a long
 * delay between FFT measurements.
 */
constexpr unsigned long SERIAL_BAUD_RATE = 115200UL;

/*
 * FFT sample count.
 *
 * The sample count must be a power of two:
 *
 *     16, 32, 64, 128, 256, ...
 *
 * A value of 128 is a reasonable compromise for an Arduino Uno:
 *
 *   - Frequency resolution is approximately 7.81 Hz.
 *   - RAM consumption remains manageable.
 *   - FFT processing time remains reasonably short.
 */
constexpr uint16_t SAMPLE_COUNT = 128U;

/*
 * Desired sampling frequency in samples per second.
 *
 * At 1000 samples per second, the highest theoretically detectable
 * frequency is 500 Hz because of the Nyquist sampling limit.
 */
constexpr double SAMPLE_RATE_HZ = 1000.0;

/*
 * Analog input pin used for signal acquisition.
 */
constexpr uint8_t ANALOG_INPUT_PIN = A0;

/*
 * Delay between completed reports.
 *
 * The actual time between reports will be slightly longer than this value
 * because sample collection, FFT processing, and serial printing also
 * consume time.
 */
constexpr unsigned long REPORT_INTERVAL_MS = 3000UL;

/*
 * Number of microseconds between ADC samples.
 *
 * At 1000 samples per second:
 *
 *     1,000,000 microseconds / 1000 = 1000 microseconds
 *
 * The sampling rate is defined as a constant, so this value is also
 * calculated at compile time.
 */
constexpr unsigned long SAMPLE_PERIOD_US =
    static_cast<unsigned long>(1000000.0 / SAMPLE_RATE_HZ);

/*
 * Minimum peak magnitude required before a frequency is considered valid.
 *
 * A grounded input still contains a few ADC counts of electrical and
 * quantization noise. Without a threshold, the FFT may report a random
 * frequency even though no meaningful signal exists.
 *
 * This value may need adjustment for the signal source:
 *
 *   - Increase it if noise is being reported as a signal.
 *   - Decrease it if weak but valid signals are being rejected.
 */
constexpr double MINIMUM_VALID_PEAK_MAGNITUDE = 5.0;

/*
 * ADC limits for a 10-bit Arduino Uno ADC.
 *
 * analogRead() normally returns values from 0 through 1023.
 */
constexpr uint16_t ADC_MINIMUM_VALUE = 0U;
constexpr uint16_t ADC_MAXIMUM_VALUE = 1023U;

/*
 * Compile-time checks.
 *
 * These prevent certain invalid configuration changes from compiling.
 */
static_assert(SAMPLE_COUNT >= 16U,
              "SAMPLE_COUNT must be at least 16.");

static_assert((SAMPLE_COUNT & (SAMPLE_COUNT - 1U)) == 0U,
              "SAMPLE_COUNT must be a power of two.");

static_assert(SAMPLE_RATE_HZ > 0.0,
              "SAMPLE_RATE_HZ must be greater than zero.");

static_assert(SAMPLE_PERIOD_US > 0UL,
              "Sample period must be at least one microsecond.");


/*===========================================================================
 * FFT Data Buffers
 *===========================================================================*/

/*
 * FFT real-number input and output buffer.
 *
 * Before the FFT:
 *   vReal[] contains ADC samples with their DC offset removed.
 *
 * After complexToMagnitude():
 *   vReal[] contains FFT magnitudes.
 */
double vReal[SAMPLE_COUNT];

/*
 * FFT imaginary-number buffer.
 *
 * The incoming ADC signal contains real-valued samples, so each imaginary
 * input value begins at zero.
 */
double vImag[SAMPLE_COUNT];

/*
 * Create the FFT object using statically allocated buffers.
 *
 * No heap allocation is performed by this sketch.
 */
ArduinoFFT<double> FFT(
    vReal,
    vImag,
    SAMPLE_COUNT,
    SAMPLE_RATE_HZ);


/*===========================================================================
 * Measurement Result Structure
 *===========================================================================*/

/*
 * Stores information about the strongest FFT bin.
 *
 * Keeping related values in one structure makes the result explicit and
 * avoids relying on several loosely related global variables.
 */
struct PeakResult
{
    bool valid;
    uint16_t binIndex;
    double frequencyHz;
    double magnitude;
};


/*===========================================================================
 * Utility Functions
 *===========================================================================*/

/*
 * Determines whether a floating-point value is usable.
 *
 * Arduino math libraries may produce NaN or infinity when a peak cannot
 * be calculated, such as when every FFT magnitude is zero.
 */
bool isValidNumber(const double value)
{
    return !isnan(value) && !isinf(value);
}


/*
 * Returns the FFT frequency represented by a specific bin.
 *
 * Formula:
 *
 *     frequency = bin index × sample rate / sample count
 */
double frequencyForBin(const uint16_t binIndex)
{
    return
        static_cast<double>(binIndex) *
        SAMPLE_RATE_HZ /
        static_cast<double>(SAMPLE_COUNT);
}


/*===========================================================================
 * ADC Sample Collection
 *===========================================================================*/

/*
 * Collects exactly SAMPLE_COUNT analog samples.
 *
 * Timing Method:
 *   A target time is calculated for every sample. The program waits until
 *   that time arrives, performs analogRead(), and advances the target by
 *   one sample period.
 *
 * Rollover Handling:
 *   micros() wraps approximately every 70 minutes on common Arduino
 *   platforms. Subtracting unsigned timer values and then interpreting
 *   the result as a signed value provides rollover-safe timing for
 *   intervals shorter than half the timer range.
 */
void collectSamples()
{
    unsigned long nextSampleTimeUs = micros();

    /*
     * This loop has a fixed upper bound, satisfying the Power-of-Ten
     * principle that loop behavior should be statically understandable.
     */
    for (uint16_t sampleIndex = 0U;
         sampleIndex < SAMPLE_COUNT;
         ++sampleIndex)
    {
        /*
         * Wait until the scheduled sample time.
         *
         * The signed subtraction remains correct even when micros()
         * rolls over from its maximum value back to zero.
         */
        while (static_cast<long>(micros() - nextSampleTimeUs) < 0L)
        {
            /*
             * Intentional busy wait.
             *
             * Interrupts remain enabled, but no other work is performed
             * because variable processing during this period would add
             * sampling jitter.
             */
        }

        const uint16_t adcValue =
            static_cast<uint16_t>(analogRead(ANALOG_INPUT_PIN));

        /*
         * analogRead() should return 0 through 1023 on the target board.
         *
         * The bounds check documents the expected range and protects the
         * FFT buffer if the code is later ported to a board or ADC routine
         * with different behavior.
         */
        if ((adcValue >= ADC_MINIMUM_VALUE) &&
            (adcValue <= ADC_MAXIMUM_VALUE))
        {
            vReal[sampleIndex] = static_cast<double>(adcValue);
        }
        else
        {
            /*
             * Defensive fallback.
             *
             * This path should not normally execute on an Arduino Uno.
             */
            vReal[sampleIndex] = 0.0;
        }

        /*
         * The original ADC samples have no imaginary component.
         */
        vImag[sampleIndex] = 0.0;

        /*
         * Advance the scheduled time rather than recalculating it from
         * the current time. This prevents small timing errors from
         * accumulating across the sample block.
         */
        nextSampleTimeUs += SAMPLE_PERIOD_US;
    }
}


/*===========================================================================
 * DC Offset Removal
 *===========================================================================*/

/*
 * Calculates and removes the average ADC value.
 *
 * Many practical Arduino signals are biased near mid-supply so that an AC
 * waveform remains between 0 V and 5 V. That bias appears as a strong
 * zero-Hz component in the FFT.
 *
 * Removing the mean allows the FFT to focus on changing signal content.
 */
double removeDCOffset()
{
    double sampleSum = 0.0;

    /*
     * First pass: calculate the total of all samples.
     */
    for (uint16_t sampleIndex = 0U;
         sampleIndex < SAMPLE_COUNT;
         ++sampleIndex)
    {
        sampleSum += vReal[sampleIndex];
    }

    const double average =
        sampleSum / static_cast<double>(SAMPLE_COUNT);

    /*
     * Second pass: subtract the calculated average from every sample.
     */
    for (uint16_t sampleIndex = 0U;
         sampleIndex < SAMPLE_COUNT;
         ++sampleIndex)
    {
        vReal[sampleIndex] -= average;
    }

    return average;
}


/*===========================================================================
 * FFT Processing
 *===========================================================================*/

/*
 * Applies the window function and performs the FFT.
 */
void performFFT()
{
    /*
     * Apply a Hamming window.
     *
     * A finite sample block usually does not begin and end at exactly the
     * same waveform phase. This discontinuity causes spectral leakage.
     *
     * The Hamming window reduces leakage at the cost of slightly widening
     * the detected frequency peak.
     */
    FFT.windowing(
        FFTWindow::Hamming,
        FFTDirection::Forward);

    /*
     * Convert the time-domain samples into complex frequency-domain data.
     */
    FFT.compute(FFTDirection::Forward);

    /*
     * Convert complex FFT values into scalar magnitudes.
     *
     * After this call, vReal[] contains the magnitude of each frequency
     * bin.
     */
    FFT.complexToMagnitude();
}


/*===========================================================================
 * Peak Detection
 *===========================================================================*/

/*
 * Finds the strongest meaningful FFT bin.
 *
 * Bin zero is intentionally skipped because it represents DC.
 *
 * Only the first half of the FFT result is searched. For a real-valued
 * input signal, the second half mirrors the first half and does not
 * represent additional independent frequencies.
 */
PeakResult findStrongestPeak()
{
    PeakResult result;

    result.valid = false;
    result.binIndex = 0U;
    result.frequencyHz = 0.0;
    result.magnitude = 0.0;

    constexpr uint16_t FIRST_SEARCH_BIN = 1U;
    constexpr uint16_t LAST_SEARCH_BIN =
        (SAMPLE_COUNT / 2U) - 1U;

    double strongestMagnitude = 0.0;
    uint16_t strongestBin = 0U;

    for (uint16_t binIndex = FIRST_SEARCH_BIN;
         binIndex <= LAST_SEARCH_BIN;
         ++binIndex)
    {
        const double currentMagnitude = vReal[binIndex];

        if (isValidNumber(currentMagnitude) &&
            (currentMagnitude > strongestMagnitude))
        {
            strongestMagnitude = currentMagnitude;
            strongestBin = binIndex;
        }
    }

    /*
     * Reject the result if the strongest magnitude does not exceed the
     * configured noise threshold.
     */
    if ((strongestBin == 0U) ||
        (strongestMagnitude < MINIMUM_VALID_PEAK_MAGNITUDE))
    {
        return result;
    }

    /*
     * Obtain the interpolated peak estimate from arduinoFFT.
     *
     * majorPeak() may estimate a frequency between FFT-bin centers,
     * producing a value such as 61.05 Hz even though the bin spacing is
     * 7.8125 Hz.
     */
    const double interpolatedFrequencyHz = FFT.majorPeak();

    result.valid = true;
    result.binIndex = strongestBin;
    result.magnitude = strongestMagnitude;

    if (isValidNumber(interpolatedFrequencyHz) &&
        (interpolatedFrequencyHz >= 0.0) &&
        (interpolatedFrequencyHz <= (SAMPLE_RATE_HZ / 2.0)))
    {
        result.frequencyHz = interpolatedFrequencyHz;
    }
    else
    {
        /*
         * If interpolation fails, use the center frequency of the
         * strongest bin instead of displaying NaN.
         */
        result.frequencyHz = frequencyForBin(strongestBin);
    }

    return result;
}


/*===========================================================================
 * Report Output
 *===========================================================================*/

/*
 * Prints a formatted report to the serial monitor.
 */
void printReport(
    const PeakResult &peak,
    const double removedDcAverage)
{
    Serial.println();
    Serial.println(F("========================================"));
    Serial.println(F(" ADC0 FFT FREQUENCY REPORT"));
    Serial.println(F("========================================"));

    Serial.print(F("Sample Count     : "));
    Serial.println(SAMPLE_COUNT);

    Serial.print(F("Sample Rate      : "));
    Serial.print(SAMPLE_RATE_HZ, 2);
    Serial.println(F(" Hz"));

    Serial.print(F("Frequency Bin    : "));
    Serial.print(
        SAMPLE_RATE_HZ /
        static_cast<double>(SAMPLE_COUNT),
        2);
    Serial.println(F(" Hz"));

    Serial.print(F("Nyquist Limit    : "));
    Serial.print(SAMPLE_RATE_HZ / 2.0, 2);
    Serial.println(F(" Hz"));

    Serial.print(F("ADC Average      : "));
    Serial.println(removedDcAverage, 2);

    /*
     * Do not print a numerical frequency when the input is grounded,
     * silent, disconnected but quiet, or below the configured threshold.
     */
    if (!peak.valid)
    {
        Serial.println(F("Peak Frequency   : No detectable signal"));
        Serial.println(F("Peak Bin         : None"));
        Serial.println(F("Peak Magnitude   : Below threshold"));
    }
    else
    {
        Serial.print(F("Peak Frequency   : "));
        Serial.print(peak.frequencyHz, 2);
        Serial.println(F(" Hz"));

        Serial.print(F("Peak Bin         : "));
        Serial.println(peak.binIndex);

        Serial.print(F("Peak Magnitude   : "));
        Serial.println(peak.magnitude, 2);
    }

    Serial.println(F("========================================"));
}


/*===========================================================================
 * Arduino Setup
 *===========================================================================*/

void setup()
{
    Serial.begin(SERIAL_BAUD_RATE);

    /*
     * On an Arduino Uno, Serial is normally ready immediately.
     *
     * A bounded wait is included so the code remains safe if ported to a
     * native-USB Arduino board. The loop cannot wait forever.
     */
    const unsigned long serialWaitStartMs = millis();
    constexpr unsigned long MAXIMUM_SERIAL_WAIT_MS = 2000UL;

    while (!Serial &&
           ((millis() - serialWaitStartMs) < MAXIMUM_SERIAL_WAIT_MS))
    {
        /*
         * Bounded wait for serial initialization.
         */
    }

    pinMode(ANALOG_INPUT_PIN, INPUT);

    Serial.println();
    Serial.println(F("ADC0 FFT Analyzer"));
    Serial.println(F("Sampling analog input A0."));
    Serial.println(F("Grounded or quiet inputs will report no signal."));
}


/*===========================================================================
 * Arduino Main Loop
 *===========================================================================*/

void loop()
{
    /*
     * Step 1:
     * Acquire one complete block of ADC samples.
     */
    collectSamples();

    /*
     * Step 2:
     * Remove the average ADC level before applying the FFT.
     */
    const double removedDcAverage = removeDCOffset();

    /*
     * Step 3:
     * Apply the Hamming window and calculate FFT magnitudes.
     */
    performFFT();

    /*
     * Step 4:
     * Find the strongest frequency component and reject insignificant
     * noise.
     */
    const PeakResult peak = findStrongestPeak();

    /*
     * Step 5:
     * Display the measurement results.
     */
    printReport(peak, removedDcAverage);

    /*
     * Step 6:
     * Wait before beginning the next measurement block.
     *
     * The fixed delay is acceptable here because the application does
     * not need to perform other work between reports.
     */
    delay(REPORT_INTERVAL_MS);
}
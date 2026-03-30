#include <Wire.h>
#include <Adafruit_SSD1306.h>

#define OLED_WIDTH 128
#define OLED_HEIGHT 64
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);

// pins
const int PIN_BUTTON = 4;
const int PIN_LASER = 25;
const int PIN_PD1 = 32;
const int PIN_PD2 = 33;

// timing
unsigned long lastButtonChange = 0;
int lastButtonState = HIGH;
const unsigned long debounceMs = 40;
const unsigned long longPressMs = 1200;

// system
bool systemOn = false;
bool inCalibrationFlow = false;
int calibStep = 0; // 0 = none, 1 = record PD1-center, 2 = record PD2-center
float offsetPD1 = 0.0f, offsetPD2 = 0.0f;
unsigned long calibrStartTime = 0;
const unsigned long darkCalMs = 1500;
bool darkCalDone = false;

// geometry & physics
const float D_mm = 2.0f; // distance between PD centers (mm)
const float L_mm = 4.3f; // total measurement span (mm)
const float PD1_length_mm = 2.7f;
const float x_edge_cm = 10.6f; // coordinate at spirit edge (cm)
float sigma_mm = 1.0f;         // initial sigma if not calibrated

// calibration storage
float V1_onPD1 = 0.0f, V2_onPD1 = 0.0f;
float V1_onPD2 = 0.0f, V2_onPD2 = 0.0f;

// utility
unsigned long darkCalT0 = 0;
float darkAcc1 = 0, darkAcc2 = 0;
int darkSamples = 0;

// functions for optics/math
float adcReadNormalized(int pin)
{
    // analogRead returns 0..4095 on ESP32 (12-bit). Convert to float > 1 to avoid log 0.
    int r = analogRead(pin);
    if (r < 1)
        r = 1;
    return (float)r;
}

// compute local displacement s (mm) relative to mid-point between PD1 and PD2
// formula: s = (sigma^2 / D) * ln(V2/V1)
float compute_s_mm(float V1, float V2, float sigma, float D)
{
    if (V1 <= 0)
        V1 = 1;
    if (V2 <= 0)
        V2 = 1;
    float lnR = log(V2 / V1);
    float s = (sigma * sigma / D) * lnR;
    return s;
}

// compute refractive index n from x_cm using user's formula:
// n = sqrt( x^2 / (h+y*sin(alpha))^2 + 1 ) * sin(alpha)
float compute_n_from_xcm(float x_cm)
{
    float h = 9.2f; // cm
    float y = 1.2f; // cm
    float alpha_deg = 70.0f;
    float alpha = alpha_deg * PI / 180.0f;
    float denom = (h + y * sin(alpha));
    float term = (x_cm * x_cm) / (denom * denom) + 1.0f;
    return sqrt(term) * sin(alpha);
}

// invert empirical model n(p) = 1.333 + 0.044 p - 0.003 p^2 -> solve quadratic for p (0..1)
float conc_from_n(float n)
{
    float A = -0.003f;
    float B = 0.044f;
    float C = 1.333f - n;
    // multiply by -1 to use positive A:
    // 0.003 p^2 - 0.044 p + (n - 1.333)=0  (as before)
    float a = 0.003f;
    float b = -0.044f;
    float c = n - 1.333f;
    float D = b * b - 4.0f * a * c;
    if (D < 0)
        return 0.0f;
    float p = (-b - sqrt(D)) / (2.0f * a); // physically meaningful root
    if (p < 0)
        p = 0;
    if (p > 1)
        p = 1;
    return p * 100.0f;
}

// sigma estimation from calibration when beam centered on PD1:
// ln(R) = D^2/(2 sigma^2)  with R = V1/V2  -> sigma^2 = D^2 / (2 ln R)
float estimate_sigma_from_pair(float v1_center, float v2_away, float D)
{
    float R = v1_center / max(1.0f, v2_away);
    if (R <= 1.01f)
        return 1.0f; // bad data -> fallback
    float denom = 2.0f * log(R);
    if (denom <= 0.0001f)
        return 1.0f;
    float sigma2 = (D * D) / denom;
    if (sigma2 <= 0)
        return 1.0f;
    return sqrt(sigma2);
}

// display helpers
void showStatus(const String &line1, const String &line2, const String &line3, const String &big)
{
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println(line1);
    display.println(line2);
    display.println(line3);
    display.setTextSize(2);
    display.println();
    display.println(big);
    display.display();
}

void setup()
{
    Serial.begin(115200);
    pinMode(PIN_BUTTON, INPUT_PULLUP);
    pinMode(PIN_LASER, OUTPUT);
    digitalWrite(PIN_LASER, LOW);

    analogReadResolution(12);

    Wire.begin(21, 22);
    display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
    display.clearDisplay();
    display.display();
    display.ssd1306_command(SSD1306_DISPLAYOFF);

    display.ssd1306_command(SSD1306_DISPLAYON);
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.println("Boot...");
    display.println("Short press: ON/OFF");
    display.println("Long press: Calib");
    display.display();
    delay(900);
    display.ssd1306_command(SSD1306_DISPLAYOFF);
}

// button handling (debounce + long press)
void handleButton()
{
    int st = digitalRead(PIN_BUTTON);
    if (st != lastButtonState)
    {
        lastButtonChange = millis();
    }
    if (millis() - lastButtonChange > debounceMs)
    {
        if (st != lastButtonState)
        {
            // edge
            if (st == LOW)
            { // pressed
                unsigned long t0 = millis();
                // wait to see if long press
                while (digitalRead(PIN_BUTTON) == LOW && (millis() - t0) < longPressMs)
                    delay(5);
                if (digitalRead(PIN_BUTTON) == LOW && (millis() - t0) >= longPressMs)
                {
                    // long press -> enter calibration flow
                    inCalibrationFlow = true;
                    calibStep = 1;
                    display.ssd1306_command(SSD1306_DISPLAYON);
                    showStatus("CALIBRATION MODE", "Step 1: put beam", "on CENTER of PD1", "Press btn");
                    // wait until released
                    while (digitalRead(PIN_BUTTON) == LOW)
                        delay(10);
                }
                else
                {
                    // short press -> toggle system
                    systemOn = !systemOn;
                    if (systemOn)
                    {
                        digitalWrite(PIN_LASER, HIGH);
                        display.ssd1306_command(SSD1306_DISPLAYON);
                        // start dark autocalibration
                        darkCalT0 = millis();
                        darkAcc1 = darkAcc2 = 0;
                        darkSamples = 0;
                        darkCalDone = false;
                        showStatus("Turning ON", "Autocalibration...", "", "");
                    }
                    else
                    {
                        // turn off
                        digitalWrite(PIN_LASER, LOW);
                        display.clearDisplay();
                        display.ssd1306_command(SSD1306_DISPLAYOFF);
                    }
                }
            }
        }
    }
    lastButtonState = st;
}

// calibration flow (called when inCalibrationFlow == true)
void calibrationStepFlow()
{
    // we expect user to press button once per step to record
    if (calibStep == 1)
    {
        // waiting for press to record PD1-centered readings
        if (digitalRead(PIN_BUTTON) == LOW)
        {
            delay(50);
            float v1 = adcReadNormalized(PIN_PD1);
            float v2 = adcReadNormalized(PIN_PD2);
            // store
            V1_onPD1 = v1;
            V2_onPD1 = v2;
            Serial.printf("Cal PD1 center: V1=%.1f V2=%.1f\n", v1, v2);
            showStatus("Recorded PD1 center", String("V1=") + String((int)v1), String("V2=") + String((int)v2), "Now point PD2");
            // wait release
            while (digitalRead(PIN_BUTTON) == LOW)
                delay(10);
            delay(300);
            calibStep = 2;
        }
    }
    else if (calibStep == 2)
    {
        if (digitalRead(PIN_BUTTON) == LOW)
        {
            delay(50);
            float v1 = adcReadNormalized(PIN_PD1);
            float v2 = adcReadNormalized(PIN_PD2);
            V1_onPD2 = v1;
            V2_onPD2 = v2;
            Serial.printf("Cal PD2 center: V1=%.1f V2=%.1f\n", v1, v2);
            showStatus("Recorded PD2 center", String("V1=") + String((int)v1), String("V2=") + String((int)v2), "Computing sigma");
            while (digitalRead(PIN_BUTTON) == LOW)
                delay(10);
            delay(300);
            // compute sigma using PD1-centered data (preferable)
            float sigma1 = estimate_sigma_from_pair(V1_onPD1, V2_onPD1, D_mm);
            float sigma2 = estimate_sigma_from_pair(V2_onPD2, V1_onPD2, D_mm); // symmetric: invert roles
            if (sigma1 > 0.1f && sigma2 > 0.1f)
                sigma_mm = (sigma1 + sigma2) * 0.5f;
            else if (sigma1 > 0.1f)
                sigma_mm = sigma1;
            else if (sigma2 > 0.1f)
                sigma_mm = sigma2;
            else
                sigma_mm = 1.0f;
            Serial.printf("Sigma estimated = %.3f mm (s1=%.3f s2=%.3f)\n", sigma_mm, sigma1, sigma2);
            showStatus("Calibration OK", String("sigma=") + String(sigma_mm, 3) + " mm", "", "");
            delay(1000);
            inCalibrationFlow = false;
            calibStep = 0;
        }
    }
}

void loop()
{
    handleButton();

    if (inCalibrationFlow)
    {
        calibrationStepFlow();
        delay(20);
        return;
    }

    if (!systemOn)
    {
        delay(80);
        return;
    }

    // dark autocalibration during first darkCalMs ms after turning on
    if (!darkCalDone)
    {
        if (millis() - darkCalT0 < darkCalMs)
        {
            // accumulate dark readings
            float a1 = adcReadNormalized(PIN_PD1);
            float a2 = adcReadNormalized(PIN_PD2);
            darkAcc1 += a1;
            darkAcc2 += a2;
            darkSamples++;
            showStatus("Autocalibrating", String("samples=") + String(darkSamples), "", "");
            delay(40);
            return;
        }
        else
        {
            // finalize dark offsets
            offsetPD1 = darkAcc1 / max(1, darkSamples);
            offsetPD2 = darkAcc2 / max(1, darkSamples);
            darkCalDone = true;
            Serial.printf("Dark offsets: PD1=%.2f PD2=%.2f\n", offsetPD1, offsetPD2);
            showStatus("Ready", String("offset1=") + String((int)offsetPD1), String("offset2=") + String((int)offsetPD2), "");
            delay(400);
        }
    }

    // read signals and subtract dark offsets
    float raw1 = adcReadNormalized(PIN_PD1) - offsetPD1;
    float raw2 = adcReadNormalized(PIN_PD2) - offsetPD2;
    if (raw1 < 1.0f)
        raw1 = 1.0f;
    if (raw2 < 1.0f)
        raw2 = 1.0f;

    // compute local displacement relative to midpoint between PD centers (mm)
    float s_mm = compute_s_mm(raw1, raw2, sigma_mm, D_mm);
    float PD1_center_mm = PD1_length_mm / 2.0f;                 // 1.35 mm from spirit edge
    float mid_between_centers_mm = PD1_center_mm + D_mm / 2.0f; // mm from spirit edge
    float center_abs_mm = mid_between_centers_mm + s_mm;        // absolute center location measured from spirit edge

    // clamp center_abs_mm within [0, L_mm]
    if (center_abs_mm < 0.0f)
        center_abs_mm = 0.0f;
    if (center_abs_mm > L_mm)
        center_abs_mm = L_mm;

    // compute x_cm for formula: x_cm = x_edge_cm - center_abs_mm/10  (since mm->cm divide by 10)
    float x_cm = x_edge_cm - (center_abs_mm / 10.0f);

    // compute refractive index and concentration
    float n = compute_n_from_xcm(x_cm);
    float alc_pct = conc_from_n(n);

    // show on OLED
    char buf1[64];
    sprintf(buf1, "s=%.2fmm sigma=%.2fmm", s_mm, sigma_mm);
    char buf2[64];
    sprintf(buf2, "PD1=%.0f PD2=%.0f", raw1, raw2);
    char buf3[64];
    sprintf(buf3, "x=%.3fcm n=%.4f", x_cm, n);
    char big[32];
    sprintf(big, "%.1f %%", alc_pct);

    showStatus(String(buf1), String(buf2), String(buf3), String(big));

    // serial debug
    Serial.printf("raw1=%.1f raw2=%.1f s=%.3fmm center=%.3fmm x=%.3fcm n=%.4f alc=%.2f\n",
                  raw1, raw2, s_mm, center_abs_mm, x_cm, n, alc_pct);

    delay(120);
}
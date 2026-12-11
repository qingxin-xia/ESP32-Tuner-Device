#include <Arduino.h>
#include <math.h>
#include "esp_dsp.h"

#include <Wire.h>
#include <Adafruit_GFX.h>    // Core graphics library
#include <Adafruit_SSD1306.h>
#include <Fonts/FreeSerif9pt7b.h>

#define MIC_PIN 36         // GPIO36 / SENSOR_VP / ADC1_CH0
#define N_SAMPLES 2048     // Higher samples = tighter frequency bins
#define SAMPLING_FREQ 8000 // 8000 Hz sampling rate

#define BUT_PIN_1 23
#define BUT_PIN_2 27

#define POT_PIN 33

#define OLED_WIDTH 128 
#define OLED_HEIGHT 64
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);

// esp-dsp requires [Real, Imag, Real, Imag...]
float fft_buffer[N_SAMPLES * 2];
float wind[N_SAMPLES];

volatile bool   isButton1Pressed         = false;
volatile bool   isButton2Pressed         = false;




// STATE MACHINE
  // state 0: initial state where you have to choose a note for tuning; go back to state 0 from 1 if you click button 1 while in state 1
  // state 1: Click button 1; this causes the the change from 0 to 1 where you detect any note
  // state 2: Click button 2 after selecting note with potentiometer; this causes the the change from 0 to 2 where you measure accuracy
    // if currently in state 1, you must press button 1 first before button 2; no way to get from state 1 to 2
    // 0 --> 1 click button 1
    // 1 --> 0 click button 1
    // 0 --> 2 click button 2
    // 2 --> 0 click button 2
    // 1 --> 2 UNDEFINED
    // 2 --> 1 click button 1
int state = 0;
int targetNote = 0;

struct Note {
  float frequency;
  const char* name;
};
const Note NOTE_MAP[] = {
  {16.35, "C0"}, {17.32, "C#0"}, {18.35, "D0"}, {19.45, "D#0"}, {20.60, "E0"}, {21.83, "F0"}, {23.12, "F#0"}, {24.50, "G0"}, {25.96, "G#0"}, {27.50, "A0"}, {29.14, "A#0"}, {30.87, "B0"},
  {32.70, "C1"}, {34.65, "C#1"}, {36.71, "D1"}, {38.89, "D#1"}, {41.20, "E1"}, {43.65, "F1"}, {46.25, "F#1"}, {49.00, "G1"}, {51.91, "G#1"}, {55.00, "A1"}, {58.27, "A#1"}, {61.74, "B1"},
  {65.41, "C2"}, {69.30, "C#2"}, {73.42, "D2"}, {77.78, "D#2"}, {82.41, "E2"}, {87.31, "F2"}, {92.50, "F#2"}, {98.00, "G2"}, {103.83, "G#2"}, {110.00, "A2"}, {116.54, "A#2"}, {123.47, "B2"},
  {130.81, "C3"}, {138.59, "C#3"}, {146.83, "D3"}, {155.56, "D#3"}, {164.81, "E3"}, {174.61, "F3"}, {185.00, "F#3"}, {196.00, "G3"}, {207.65, "G#3"}, {220.00, "A3"}, {233.08, "A#3"}, {246.94, "B3"},
  {261.63, "C4"}, {277.18, "C#4"}, {293.66, "D4"}, {311.13, "D#4"}, {329.63, "E4"}, {349.23, "F4"}, {369.99, "F#4"}, {392.00, "G4"}, {415.30, "G#4"}, {440.00, "A4"}, {466.16, "A#4"}, {493.88, "B4"},
  {523.25, "C5"}, {554.37, "C#5"}, {587.33, "D5"}, {622.25, "D#5"}, {659.25, "E5"}, {698.46, "F5"}, {739.99, "F#5"}, {783.99, "G5"}, {830.61, "G#5"}, {880.00, "A5"}, {932.33, "A#5"}, {987.77, "B5"},
  {1046.50, "C6"}, {1108.73, "C#6"}, {1174.66, "D6"}, {1244.51, "D#6"}, {1318.51, "E6"}, {1396.91, "F6"}, {1479.98, "F#6"}, {1567.98, "G6"}, {1661.22, "G#6"}, {1760.00, "A6"}, {1864.66, "A#6"}, {1975.53, "B6"},
  {2093.00, "C7"}, {2217.46, "C#7"}, {2349.32, "D7"}, {2489.02, "D#7"}, {2637.02, "E7"}, {2793.83, "F7"}, {2959.96, "F#7"}, {3135.96, "G7"}, {3322.44, "G#7"}, {3520.00, "A7"}, {3729.31, "A#7"}, {3951.07, "B7"}, {4186.01, "C8"},
};
const int NOTE_COUNT = sizeof(NOTE_MAP) / sizeof(Note);

// map a calculated frequency to the closest real note
const char* mapFrequencyToNote(float freq) {
  if (freq < 15.0) return "Too Low";
  int closestIdx = 0;
  float minDiff = abs(freq - NOTE_MAP[0].frequency);
  
  for (int i = 1; i < NOTE_COUNT; i++) {
    float diff = abs(freq - NOTE_MAP[i].frequency);
    if (diff < minDiff) {
      minDiff = diff;
      closestIdx = i;
    }
  }
  return NOTE_MAP[closestIdx].name;
}

int mapFrequencyToNoteIndex(float freq) {
  if (freq < 100.0) return -1;
  int closestIdx = 0;
  float minDiff = abs(freq - NOTE_MAP[0].frequency);
  
  for (int i = 1; i < NOTE_COUNT; i++) {
    float diff = abs(freq - NOTE_MAP[i].frequency);
    if (diff < minDiff) {
      minDiff = diff;
      closestIdx = i;
    }
  }
  return closestIdx;
}

struct FFTnote {
  float magnitude;
  float peakFreq;
};

struct FFTnote findFrequency() {
  unsigned long sampling_period_us = round(1000000 * (1.0 / SAMPLING_FREQ));
  
  // Precise timing loop to capture audio samples
  for (int i = 0; i < N_SAMPLES; i++) {
    unsigned long start_time = micros();
    
    // Read raw ADC (0-4095), center around zero by subtracting midpoint (2048)
    float raw_sample = (float)analogRead(MIC_PIN) - 2048.0; 
    
    // Assign to real buffer slot, multiplying by window coefficient
    fft_buffer[i * 2] = raw_sample * wind[i]; 
    fft_buffer[(i * 2) + 1] = 0.0; // Imaginary slot remains 0
    
    // Wait until it's time for the next sample point (125us for 8kHz)
    while ((micros() - start_time) < sampling_period_us) {}
  }

  // Compute radix-2 Complex FFT
  dsps_fft2r_fc32(fft_buffer, N_SAMPLES);
  dsps_bit_rev_fc32(fft_buffer, N_SAMPLES); // Fixes buffer bin order

  // Peak Finding
  float max_magnitude = 0;
  int peak_bin = 0;

  // Search only up to the Nyquist frequency (half the sample size)
  for (int i = 2; i < N_SAMPLES / 2; i++) { // Skip bin 0 and 1 to ignore DC offset/hum
    float real = fft_buffer[i * 2];
    float imag = fft_buffer[(i * 2) + 1];
    float magnitude = sqrt(real * real + imag * imag);

    if (magnitude > max_magnitude) {
      max_magnitude = magnitude;
      peak_bin = i;
    }
  }

  // Calculate peak frequency 
  float peak_frequency = (float)peak_bin * SAMPLING_FREQ / N_SAMPLES;
  return {max_magnitude, peak_frequency};
}

void senseButton1Pressed() {
    if (!isButton1Pressed) {
        isButton1Pressed = true;
    }
}

void senseButton2Pressed() {
    if (!isButton2Pressed) {
        isButton2Pressed = true;
    }
}

void setup() {

  // OLED
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) { // Address 0x3D for 128x64
      Serial.println(F("SSD1306 allocation failed"));
      for(;;);
  }
  delay(2000);
  display.clearDisplay();
  display.setTextSize(1);
  //display.setFont(&FreeSerif9pt7b);
  display.setTextColor(WHITE);
  display.setCursor(10, 30);
  display.println("Start");
  display.display();


  // BUTTONS
  // button press pulls pin LOW so configure HIGH
  pinMode(BUT_PIN_1,INPUT_PULLUP);
  // use an interrupt to sense when the button is pressed
  attachInterrupt(digitalPinToInterrupt(BUT_PIN_1), senseButton1Pressed, FALLING);
  isButton1Pressed = false;

  pinMode(BUT_PIN_2,INPUT_PULLUP);
  // use an interrupt to sense when the button is pressed
  attachInterrupt(digitalPinToInterrupt(BUT_PIN_2), senseButton2Pressed, FALLING);
  isButton2Pressed = false;



  // MIC
  Serial.begin(115200);
  pinMode(MIC_PIN, INPUT);
  // Set ADC attenuation to handle full 0-3.3V range from the mic module
  analogSetAttenuation(ADC_11db); //
  // 1. Initialize ESP-DSP for a 2048 point radix-2 FFT
  esp_err_t ret = dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE);
  if (ret != ESP_OK) {
    Serial.println("Failed to initialize ESP-DSP!");
    while (1);
  }
  // 2. Pre-generate Hann window to isolate single notes clearly
  dsps_wind_hann_f32(wind, N_SAMPLES);
}

void stateMachine() {
  int oldState = state;
  if (isButton1Pressed) {
    if (state == 1){
        state = 0;
    } else {
      state = 1;
    }
    //Serial.print(state);
    isButton1Pressed = false;
  }

  if (isButton2Pressed) {
    if (state == 2){
      state = 0;
    } else {
      state = 2;
    }
    //Serial.print(state);
    isButton2Pressed = false;
  }

  if (oldState != state) {
    delay(100);
    display.clearDisplay();
    display.display();
  }
}

void state_0() {
  int binIndex = analogRead(POT_PIN) * NOTE_COUNT / 2048;
  if (targetNote != binIndex) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setCursor(10, 30);

    display.println("Choose Note:\n");
    if (binIndex > 0) {
      display.print(NOTE_MAP[binIndex-1].name);
      display.print("  ");
    } else {
      display.print("     ");
    }

    display.setTextSize(2);
    display.print(NOTE_MAP[binIndex].name);
    //display.print(" ");


    if (binIndex < NOTE_COUNT-1) {
      display.setTextSize(1);
      display.print("  ");
      display.print(NOTE_MAP[binIndex+1].name);
    } 
    display.display();
    targetNote = binIndex;
  }
}

void state_1(float mag, float peak) {

  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(10, 10);

  display.print("Target Note: ");
  display.setTextSize(2);
  display.println(NOTE_MAP[targetNote].name);
  display.setTextSize(1);
  display.println(peak);

  float targetFreq = NOTE_MAP[targetNote].frequency;

  // out of bounds frequency
  if (peak <= targetFreq) { // flat
    if (targetNote == 0) {
      display.print("too flat");
      Serial.print("1000.000;");
    } else {
      float lowerBoundFreq = NOTE_MAP[targetNote - 1].frequency;
      if (peak < lowerBoundFreq) {
        display.print("too flat:detected ");
        display.print(mapFrequencyToNote(peak));
        Serial.print("1000.000;");
      } else {
        float accuracy = 1200 * log2f(peak/targetFreq);
        display.print(accuracy, 3);
        display.print("% flat");
        Serial.printf("%.3f;", accuracy);
      }
    }
  } else {
    if (targetNote == NOTE_COUNT - 1) {
      display.print("too sharp");
      Serial.print("1000.000;");
    } else {
      float upperBoundFreq = NOTE_MAP[targetNote + 1].frequency;
      if (peak > upperBoundFreq) {
        display.print("too sharp:detected ");
        display.print(mapFrequencyToNote(peak));
        Serial.print("1000.000;");
      } else {
        float accuracy = 1200 * log2(peak/targetFreq);
        display.print(accuracy, 3);
        display.print("% sharp");
        Serial.printf("%.3f;", accuracy);
      }
    }
  }
  display.display();
  Serial.printf("%.3f;%d\n", peak, mapFrequencyToNoteIndex(peak));
}

void state_2(float mag, float peak) {
  // Set a noise gate threshold so ambient silence isn't registered as a note
  if (mag > 1500.0) { 
    display.clearDisplay();
    display.setCursor(10, 30);

    display.setTextSize(1);
    display.println("Detected Note:\n");

    display.setTextSize(2);
    display.print(mapFrequencyToNote(peak));
    // Serial.printf("%.3f;%d\n", peak, mapFrequencyToNoteIndex(peak));
    display.display();


    int detectedNote = mapFrequencyToNoteIndex(peak);
    float targetFreq = NOTE_MAP[detectedNote].frequency;
    // out of bounds frequency
    if (peak <= targetFreq) { // flat
      if (detectedNote == 0) {
        Serial.print("1000.000;");
      } else {
        float lowerBoundFreq = NOTE_MAP[detectedNote - 1].frequency;
        if (peak < lowerBoundFreq) {
          Serial.print("1000.000;");
        } else {
          float accuracy = 1200 * log2f(peak/targetFreq);
          Serial.printf("%.3f;", accuracy);
        }
      }
    } else {
      if (detectedNote == NOTE_COUNT - 1) {
        Serial.print("1000.000;");
      } else {
        float upperBoundFreq = NOTE_MAP[detectedNote + 1].frequency;
        if (peak > upperBoundFreq) {
          Serial.print("1000.000;");
        } else {
          float accuracy = 1200 * log2(peak/targetFreq);
          Serial.printf("%.3f;", accuracy);
        }
      }
    }
    Serial.printf("%.3f;%d\n", peak, mapFrequencyToNoteIndex(peak));
  }
}

void loop() {
  stateMachine();
  if (state == 0) {
    state_0();
  } else {
      FFTnote val = findFrequency();
      if (state == 1) {
        state_1(val.magnitude, val.peakFreq);
      } else {
        state_2(val.magnitude, val.peakFreq);
      }
  }
  
  delay(100); // Small cooldown before the next block read
}

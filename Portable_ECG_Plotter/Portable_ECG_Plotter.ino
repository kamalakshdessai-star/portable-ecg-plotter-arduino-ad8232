/*
  ============================================================================
  PORTABLE ECG PLOTTER  —  Arduino Uno + AD8232 Single-Lead Heart Monitor
  ============================================================================
  Project   : Portable ECG Machine
  Team      : Ashwin Telang, Kamalaksh Dessai, Ashmit Pyati, Smruti B
  Dept.     : Automation & Robotics, KLE Technological University

  WHAT THIS SKETCH DOES
  ----------------------------------------------------------------------------
  Your original code only did a raw analogRead() on 3 pins (leftover from an
  accelerometer example — that's why the Serial Plotter showed 3 almost
  identical spikes: all 3 pins were seeing the same electrical signal).

  This version actually implements the pipeline your report describes in
  Chapter 6.2 (Selection of Algorithm):
      detect -> filter (baseline removal + smoothing) -> QRS/R-peak detect
      -> calculate BPM -> plot everything in real time
  It also uses the AD8232's LO+ / LO- leads-off pins, which your hardware
  already has wired (visible in your photos) but your old code never read.

  HARDWARE WIRING (AD8232 breakout -> Arduino Uno)
  ----------------------------------------------------------------------------
    AD8232 OUTPUT  -> Arduino A0     (analog ECG signal)
    AD8232 LO+     -> Arduino D10    (leads-off detect, digital)
    AD8232 LO-     -> Arduino D11    (leads-off detect, digital)
    AD8232 3.3V    -> Arduino 3.3V
    AD8232 GND     -> Arduino GND
    AD8232 SDN     -> not connected (module stays always-on)

  Electrode placement (3 snap electrodes, standard Einthoven lead II):
    RA (green)  -> right arm / right collarbone
    LA (yellow) -> left arm / left collarbone
    RL (red)    -> right leg / lower right torso (reference/ground electrode)

  If your wiring differs, just change the 3 #define pins below — nothing
  else in the code needs to change.

  HOW TO VIEW THE OUTPUT
  ----------------------------------------------------------------------------
  Arduino IDE -> Tools -> Serial Plotter, baud rate 9600 (must match
  Serial.begin below). You will see 3 labelled traces:
      ECG        -> the actual filtered heartbeat waveform
      Threshold  -> the adaptive line used to detect each beat
      BPMx5      -> live heart rate, scaled x5 so it sits on the same
                    graph as the ECG trace (divide the number by 5 to
                    get real BPM)
  ============================================================================
*/

// ---------------------------------------------------------------------------
// PIN CONFIGURATION
// ---------------------------------------------------------------------------
#define ECG_PIN     A0   // AD8232 OUTPUT
#define LO_PLUS_PIN 10   // AD8232 LO+
#define LO_MINUS_PIN 11  // AD8232 LO-
#define STATUS_LED  13   // built-in LED, blinks when leads are off

// ---------------------------------------------------------------------------
// TUNABLE PARAMETERS
// ---------------------------------------------------------------------------
const unsigned long SAMPLE_INTERVAL_MS = 4;    // ~250 Hz sampling rate
const float BASELINE_ALPHA   = 0.002;          // how fast the baseline (wander) tracks — smaller = slower
const float SMOOTH_ALPHA     = 0.35;           // low-pass smoothing of the signal after baseline removal
const float ENVELOPE_DECAY   = 0.0015;         // how fast the peak-envelope relaxes between beats
const float THRESHOLD_RATIO  = 0.45;           // beat fires when signal > (envelope * this ratio)
const unsigned long REFRACTORY_MS = 250;       // ignore new beats for this long after one fires (=240 BPM max)
const unsigned long BPM_TIMEOUT_MS = 3000;     // if no beat detected in this time, BPM resets to 0

// ---------------------------------------------------------------------------
// INTERNAL STATE
// ---------------------------------------------------------------------------
unsigned long lastSampleTime = 0;
unsigned long lastBeatTime   = 0;

float baseline   = 0;   // slow-moving average -> approximates baseline wander
float smoothed   = 0;   // baseline-removed, low-pass filtered ECG signal
float envelope   = 0;   // tracks recent peak amplitude, used for adaptive threshold

bool  baselineInit = false;
int   currentBPM  = 0;

void setup() {
  Serial.begin(9600);

  pinMode(LO_PLUS_PIN, INPUT);
  pinMode(LO_MINUS_PIN, INPUT);
  pinMode(STATUS_LED, OUTPUT);

  // Print header labels once — Arduino IDE 2.x Serial Plotter uses these
  // as the legend for each trace.
  Serial.println("ECG,Threshold,BPMx5");
}

void loop() {
  unsigned long now = millis();

  if (now - lastSampleTime < SAMPLE_INTERVAL_MS) {
    return;   // non-blocking wait until it's time for the next sample
  }
  lastSampleTime = now;

  bool leadsOff = (digitalRead(LO_PLUS_PIN) == HIGH) || (digitalRead(LO_MINUS_PIN) == HIGH);
  digitalWrite(STATUS_LED, leadsOff ? HIGH : LOW);

  if (leadsOff) {
    // Electrodes not making good contact with skin — hold everything flat
    // instead of plotting garbage noise.
    Serial.print(0);
    Serial.print(",");
    Serial.print(0);
    Serial.print(",");
    Serial.println(0);
    return;
  }

  int raw = analogRead(ECG_PIN);
  processSample(raw, now);
}

// ---------------------------------------------------------------------------
// Filters the raw sample, runs R-peak detection, updates BPM, and plots.
// ---------------------------------------------------------------------------
void processSample(int raw, unsigned long now) {

  // --- 1. First-ever reading: seed the baseline so we don't get a huge
  //        spike while the filter "warms up".
  if (!baselineInit) {
    baseline = raw;
    smoothed = 0;
    baselineInit = true;
  }

  // --- 2. High-pass filter: track a slow baseline and subtract it off.
  //        This removes DC offset and slow baseline wander (breathing,
  //        electrode drift) — exactly the "applyHighPassFilter" step
  //        described in the report's pseudocode.
  baseline += BASELINE_ALPHA * (raw - baseline);
  float highPassed = raw - baseline;

  // --- 3. Low-pass filter: smooth out high-frequency noise (muscle
  //        artifacts, mains hum) — the "applyLowPassFilter" step.
  smoothed += SMOOTH_ALPHA * (highPassed - smoothed);

  // --- 4. Adaptive envelope + threshold, used for QRS / R-peak detection.
  float rectified = abs(smoothed);
  if (rectified > envelope) {
    envelope = rectified;                 // jump up instantly on a strong beat
  } else {
    envelope -= ENVELOPE_DECAY * envelope; // relax slowly between beats
  }
  float threshold = envelope * THRESHOLD_RATIO;

  // --- 5. Beat detection: signal crosses the adaptive threshold, and we're
  //        outside the refractory window (so one R-wave isn't counted twice).
  bool beatDetected = false;
  if (smoothed > threshold && (now - lastBeatTime) > REFRACTORY_MS) {
    beatDetected = true;

    if (lastBeatTime != 0) {
      unsigned long rrInterval = now - lastBeatTime;      // time between beats
      int instantBPM = 60000 / rrInterval;
      if (instantBPM > 30 && instantBPM < 220) {          // sanity-check the reading
        // simple smoothing so the displayed BPM doesn't jump around
        currentBPM = (currentBPM == 0) ? instantBPM : (0.7 * currentBPM + 0.3 * instantBPM);
      }
    }
    lastBeatTime = now;
  }

  // If no beat has been seen for a while, assume contact was lost/heart rate unknown
  if (lastBeatTime != 0 && (now - lastBeatTime) > BPM_TIMEOUT_MS) {
    currentBPM = 0;
  }

  plotToSerial(smoothed, threshold, beatDetected);
}

// ---------------------------------------------------------------------------
// Sends one line of comma-separated values to the Serial Plotter.
// ---------------------------------------------------------------------------
void plotToSerial(float ecgValue, float thresholdValue, bool beatDetected) {
  // Offset the filtered signal so it plots as a positive waveform
  // (Serial Plotter auto-scales, but a fixed offset keeps the trace stable).
  float ecgForPlot = ecgValue + 400;
  float thresholdForPlot = thresholdValue + 400;

  // Draw a brief spike on beat detection so you can visually confirm
  // every R-wave the algorithm caught.
  if (beatDetected) {
    ecgForPlot += 100;
  }

  Serial.print(ecgForPlot);
  Serial.print(",");
  Serial.print(thresholdForPlot);
  Serial.print(",");
  Serial.println(currentBPM * 5);   // x5 so it sits visibly on the same graph
}

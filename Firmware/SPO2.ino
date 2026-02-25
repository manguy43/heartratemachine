#include "spo2.h"
#include <math.h>

bool interrupt = false;

// Capture samples into buffers
void spo2_new_measurement(MAX30105 *sensor, spo2_system *spo2) {
  unsigned long timer = millis();

  for (uint8_t i = 0; i < BUFFER_SIZE; i++) {
    while (sensor->available() == 0) sensor->check();

    spo2->buffer_red[i] = sensor->getRed();
    spo2->buffer_ir[i]  = sensor->getIR();

    sensor->nextSample();

    if (interrupt) {
      interrupt = false;
      break;
    }
  }

  spo2->time_ms = (int)(millis() - timer);
}

void spo2_init(spo2_system *spo2) {
  spo2->current_hr = 0;
  spo2->current_spo2 = 0;
  spo2->avg_hr_i = 0;

  for (uint8_t i = 0; i < HR_AVERAGE_WINDOW; i++) {
    spo2->avg_hr[i] = 0;
  }
}

// Remove DC (mean) from signal
void spo2_normalize_data(spo2_system *spo2) {
  long sum_red = 0;
  long sum_ir = 0;

  for (uint8_t i = 0; i < BUFFER_SIZE; i++) {
    sum_red += spo2->buffer_red[i];
    sum_ir  += spo2->buffer_ir[i];
  }

  spo2->average_red = (int32_t)(sum_red / BUFFER_SIZE);
  spo2->average_ir  = (int32_t)(sum_ir  / BUFFER_SIZE);

  for (uint8_t i = 0; i < BUFFER_SIZE; i++) {
    spo2->buffer_red[i] -= spo2->average_red;
    spo2->buffer_ir[i]  -= spo2->average_ir;
  }
}

// SpO2 estimation via RMS ratio (simple empirical mapping)
bool spo2_update_spo2(spo2_system *spo2) {
  double red_rms = 0;
  double ir_rms  = 0;

  for (uint8_t i = 0; i < BUFFER_SIZE; i++) {
    red_rms += (double)spo2->buffer_red[i] * (double)spo2->buffer_red[i];
    ir_rms  += (double)spo2->buffer_ir[i]  * (double)spo2->buffer_ir[i];
  }

  red_rms = sqrt(red_rms / BUFFER_SIZE);
  ir_rms  = sqrt(ir_rms  / BUFFER_SIZE);

  if (ir_rms < 1.0 || red_rms < 1.0) return false;

  spo2->current_r = (float)(red_rms / ir_rms);

  int spo2_est = (int)(110.0f - 25.0f * spo2->current_r);
  if (spo2_est > 100) spo2_est = 100;
  if (spo2_est < 0)   spo2_est = 0;

  spo2->current_spo2 = (uint8_t)spo2_est;
  return true;
}

// HR estimation via zero-crossings + averaging
bool spo2_update_hr(spo2_system *spo2) {
  // quick quality gate
  int32_t min_v =  2147483647;
  int32_t max_v = -2147483647;

  for (uint8_t i = 0; i < BUFFER_SIZE; i++) {
    if (spo2->buffer_ir[i] < min_v) min_v = spo2->buffer_ir[i];
    if (spo2->buffer_ir[i] > max_v) max_v = spo2->buffer_ir[i];
  }

  uint32_t prom = (uint32_t)(max_v - min_v);
  if (prom < 500) {
    spo2->current_hr = 0;
    return false;
  }

  // count down-going zero crossings
  int beats = 0;
  for (uint8_t i = 1; i < BUFFER_SIZE; i++) {
    int32_t prev = spo2->buffer_ir[i - 1];
    int32_t cur  = spo2->buffer_ir[i];
    if (prev > 0 && cur <= 0) beats++;
  }

  if (spo2->time_ms <= 0) return false;

  float seconds = (float)spo2->time_ms / 1000.0f;
  float bpm = (seconds > 0.0f) ? ((float)beats / seconds) * 60.0f : 0.0f;

  if (bpm < 20 || bpm > 240) {
    spo2->current_hr = 0;
    return false;
  }

  uint8_t hr_now = (uint8_t)(bpm + 0.5f);

  // moving average
  spo2->avg_hr[spo2->avg_hr_i % HR_AVERAGE_WINDOW] = hr_now;
  spo2->avg_hr_i++;

  uint16_t sum = 0;
  for (uint8_t i = 0; i < HR_AVERAGE_WINDOW; i++) sum += spo2->avg_hr[i];
  spo2->current_hr = (uint8_t)(sum / HR_AVERAGE_WINDOW);

  return true;
}

void spo2_update_all(spo2_system *spo2) {
  spo2_normalize_data(spo2);
  spo2_update_spo2(spo2);
  spo2_update_hr(spo2);
}
#ifndef SPO2_H
#define SPO2_H

#include <stdint.h>
#include <stdbool.h>
#include "MAX30105.h"

#define BUFFER_SIZE 75
#define HR_AVERAGE_WINDOW 8   // smoothing for HR stability

typedef struct {
  int time_ms;
  float current_r;
  uint8_t current_spo2;
  uint8_t current_hr;
  uint8_t avg_hr[HR_AVERAGE_WINDOW];
  uint8_t avg_hr_i;
  int32_t average_red;
  int32_t average_ir;
  int buffer_red[BUFFER_SIZE];
  int buffer_ir[BUFFER_SIZE];
} spo2_system;

void spo2_new_measurement(MAX30105 *sensor, spo2_system *spo2);

void spo2_normalize_data(spo2_system *spo2);
bool spo2_update_spo2(spo2_system *spo2);
bool spo2_update_hr(spo2_system *spo2);
void spo2_update_all(spo2_system *spo2);
void spo2_init(spo2_system *spo2);

#endif
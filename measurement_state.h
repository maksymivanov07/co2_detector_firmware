#pragma once

enum class SensorPhase : uint8_t { retry, stopping, command_wait, measuring };
enum class SensorCommand : uint8_t { none, self_test, recalibrate };
struct SensorState {
  SensorPhase phase = SensorPhase::retry;
  SensorCommand command = SensorCommand::none;
  uint32_t phase_ms = 0, poll_ms = 0, sample_ms = 0, failures = 0, restarts = 0;
  uint16_t co2 = 0, reference = 0;
  float temperature = 0, humidity = 0, offset = 0;
  uint16_t altitude = 0, asc = 0;
  uint64_t serial = 0;
  uint8_t errors = 0;
  bool valid = false;
  char result[96] = "Not run";
} sensor;

struct HistoryRecord {
  uint32_t epoch = 0, uptime_minute = 0;
  uint16_t co2 = 0;
  int16_t temperature = 0;
  uint16_t humidity = 0;
  uint8_t night = 0, valid = 0;
};
HistoryRecord history[HISTORY_SIZE];
uint16_t history_head = 0, history_count = 0;
uint32_t history_seq=0, history_generation=0;
struct MinuteState {
  uint32_t last_ms = 0, count = 0, co2_sum = 0;
  float temperature_sum = 0, humidity_sum = 0;
} minute_state;
struct PeriodStats {
  uint64_t sum = 0;
  uint32_t seconds = 0, above_seconds = 0;
  uint16_t peak = 0;
} night_stats, last_night, lifetime_stats;
struct NightReports {
  static constexpr uint8_t capacity=7;
  PeriodStats entries[capacity]{};
  uint8_t head=0, count=0;
} reports;
static_assert(sizeof(reports)+sizeof(lifetime_stats)<=200,"Report RAM budget");
struct AnalysisState {
  bool alarm = false, alarm_pending = false, low_pending = false, suspicious = false;
  bool night_active = false, vent_active = false, vent_done = false, vent_pending = false;
  uint32_t alarm_ms = 0, low_ms = 0, tick_ms = 0, vent_ms = 0, vent_below_ms = 0;
  uint32_t vent_seconds = 0;
  uint16_t vent_start = 0, vent_current = 0, peak = 0;
  float slope = 0;
  bool trend_valid = false;
} analysis;

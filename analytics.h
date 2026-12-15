#pragma once

void on_sample(uint32_t now) {
  ++minute_state.count; minute_state.co2_sum+=sensor.co2;
  minute_state.temperature_sum+=sensor.temperature; minute_state.humidity_sum+=sensor.humidity;
  analysis.peak=max(analysis.peak,sensor.co2);
  (void)now;
}

// Descriptive display bands, not a thermal comfort model.
int temperature_band() {
  const int t=lroundf(sensor.temperature*10);
  return t<140?0:t<180?1:t<210?2:t<240?3:t<270?4:t<=300?5:6;
}
int humidity_band() {
  const int rh=lroundf(sensor.humidity);
  return rh<25?0:rh<30?1:rh<=50?2:rh<60?3:rh<=70?4:5;
}
int climate_direction(bool temperature) {
  // Compare two pairs of minute means across a five-minute window.
  if (history_count<5 || history_seq<5 || elapsed(millis(),minute_state.last_ms,65000)) return 0;
  int delta=0;
  for (int i=0;i<5;++i) {
    const auto& r=history[(history_head+HISTORY_SIZE-1-i)%HISTORY_SIZE];
    if (!r.valid) return 0;
    const int value=temperature?r.temperature:r.humidity;
    delta+=(i<2?1:i>2?-1:0)*value;
  }
  const int threshold=temperature?40:200; // twice 0.2 C or 1 percentage point
  return delta>=threshold?1:delta<=-threshold?-1:0;
}
void compute_trend() {
  // Linear regression of the last five one-minute slots; no bridging missing data.
  analysis.trend_valid=false; analysis.slope=0;
  if (history_count<3) return;
  double sx=0,sy=0,sxx=0,sxy=0; int n=0;
  for (int back=min(static_cast<int>(history_count),5)-1;back>=0;--back) {
    const HistoryRecord& r=history[(history_head+HISTORY_SIZE-1-back)%HISTORY_SIZE];
    if (!r.valid) { sx=sy=sxx=sxy=0; n=0; continue; }
    double x=-back; sx+=x; sy+=r.co2; sxx+=x*x; sxy+=x*r.co2; ++n;
  }
  const double denominator=n*sxx-sx*sx;
  if (n>=3 && denominator>0) { analysis.slope=(n*sxy-sx*sy)/denominator; analysis.trend_valid=true; }
}
// Forecast only when all four minute-to-minute changes agree with the slope.
bool stable_trend(uint32_t now) {
  if (!sample_fresh(now) || analysis.suspicious || !analysis.trend_valid ||
      history_count<5 || fabsf(analysis.slope)<5 || elapsed(now,minute_state.last_ms,65000)) return false;
  const float tolerance=fabsf(analysis.slope)*0.5f;
  for (int i=1;i<=4;++i) {
    const auto& newer=history[(history_head+HISTORY_SIZE-i)%HISTORY_SIZE];
    const auto& older=history[(history_head+HISTORY_SIZE-i-1)%HISTORY_SIZE];
    if (!older.valid || !newer.valid || fabsf(newer.co2-older.co2-analysis.slope)>tolerance) return false;
  }
  return true;
}
int alarm_eta_minutes(uint32_t now) {
  if (sensor.co2>=cfg.alarm_ppm || analysis.slope<=0 || !stable_trend(now)) return 0;
  const int minutes=ceilf((cfg.alarm_ppm-sensor.co2)/analysis.slope);
  return minutes<=120?minutes:0;
}
int vent_eta_minutes(uint32_t now) {
  if (!analysis.vent_active || !elapsed(now,analysis.vent_ms,300000) || sensor.co2<=cfg.vent_target ||
      analysis.slope>=0 || !stable_trend(now)) return 0;
  const int minutes=ceilf((cfg.vent_target-sensor.co2)/analysis.slope)+1;
  return minutes<=120?minutes:0;
}
void append_history(const HistoryRecord& record) {
  ++history_seq;
  history[history_head]=record; history_head=(history_head+1)%HISTORY_SIZE;
  if (history_count<HISTORY_SIZE) ++history_count;
}
void record_exposure(PeriodStats& stats, uint32_t seconds) {
  stats.sum+=static_cast<uint64_t>(sensor.co2)*seconds;
  stats.seconds+=seconds;
  if (sensor.co2>=cfg.alarm_ppm) stats.above_seconds+=seconds;
  stats.peak=max(stats.peak,sensor.co2);
}
PeriodStats recent_nights() {
  PeriodStats total;
  for (int i=0;i<reports.count;++i) {
    const auto& entry=reports.entries[i];
    total.sum+=entry.sum; total.seconds+=entry.seconds;
    total.above_seconds+=entry.above_seconds; total.peak=max(total.peak,entry.peak);
  }
  return total;
}
void update_analytics(uint32_t now) {
  if (elapsed(now,minute_state.last_ms,60000)) {
    const uint32_t slots=(now-minute_state.last_ms)/60000;
    // A long blocked interval must become gaps, not a falsely continuous chart.
    for (uint32_t i=1;i<min(slots,static_cast<uint32_t>(HISTORY_SIZE));++i) {
      HistoryRecord gap; gap.uptime_minute=uptime_ms/60000-(slots-i); append_history(gap);
    }
    HistoryRecord record; record.epoch=epoch_now(); record.uptime_minute=uptime_ms/60000; record.night=light.night;
    if (minute_state.count && slots==1) {
      record.valid=1; record.co2=minute_state.co2_sum/minute_state.count;
      record.temperature=lroundf(minute_state.temperature_sum/minute_state.count*100);
      record.humidity=lroundf(minute_state.humidity_sum/minute_state.count*100);
    }
    append_history(record); minute_state=MinuteState{}; minute_state.last_ms=now;
    compute_trend(); display_dirty=true;
  }
  if (!elapsed(now,analysis.tick_ms,1000)) return;
  display_dirty=true;
  uint32_t seconds=min((now-analysis.tick_ms)/1000,static_cast<uint32_t>(2)); analysis.tick_ms=now;
  const bool fresh=sample_fresh(now);
  if (light.night && !analysis.night_active) { night_stats=PeriodStats{}; analysis.night_active=true; }
  if (!light.night && analysis.night_active) {
    analysis.night_active=false;
    if (night_stats.seconds) {
      last_night=night_stats;
      reports.entries[reports.head]=night_stats;
      reports.head=(reports.head+1)%NightReports::capacity;
      if (reports.count<NightReports::capacity) ++reports.count;
      event_log("Night summary ready");
    }
  }
  if (fresh) {
    record_exposure(lifetime_stats,seconds);
    if (analysis.night_active) record_exposure(night_stats,seconds);
  }
  if (!fresh) { analysis.alarm=analysis.alarm_pending=analysis.low_pending=analysis.suspicious=false; analysis.vent_pending=false; }
  else {
    if (sensor.co2>=cfg.alarm_ppm) {
      if (!analysis.alarm_pending) { analysis.alarm_pending=true; analysis.alarm_ms=now; }
      if (!analysis.alarm && elapsed(now,analysis.alarm_ms,cfg.alarm_seconds*1000UL)) { analysis.alarm=true; event_log("CO2 threshold exceeded persistently"); }
    } else {
      analysis.alarm_pending=false;
      if (sensor.co2<cfg.alarm_ppm-cfg.co2_hysteresis) analysis.alarm=false;
    }
    if (sensor.co2<300) {
      if (!analysis.low_pending) { analysis.low_pending=true; analysis.low_ms=now; }
      if (elapsed(now,analysis.low_ms,120000)) analysis.suspicious=true;
    } else analysis.low_pending=analysis.suspicious=false;
  }
  if (analysis.vent_active) {
    analysis.vent_seconds=(now-analysis.vent_ms)/1000;
    if (fresh) {
      analysis.vent_current=sensor.co2;
      if (sensor.co2<=cfg.vent_target) {
        if (!analysis.vent_pending) { analysis.vent_pending=true; analysis.vent_below_ms=now; }
        if (elapsed(now,analysis.vent_below_ms,60000)) { analysis.vent_active=false; analysis.vent_done=true; event_log("Ventilation target maintained for 60s"); }
      } else analysis.vent_pending=false;
    }
    if (analysis.vent_seconds>=86400) { analysis.vent_active=false; event_log("Ventilation session ended after 24h"); }
  }
}

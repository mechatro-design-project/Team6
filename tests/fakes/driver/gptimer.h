#pragma once
#include <stdint.h>
#include "gpio.h"
struct FakeTimer;
using gptimer_handle_t = FakeTimer*;
struct gptimer_alarm_event_data_t {};
using gptimer_alarm_cb_t = bool (*)(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*);
constexpr int GPTIMER_CLK_SRC_DEFAULT = 0, GPTIMER_COUNT_UP = 0;
struct gptimer_config_t { int clk_src; int direction; uint32_t resolution_hz; };
struct gptimer_event_callbacks_t { gptimer_alarm_cb_t on_alarm; };
struct gptimer_alarm_config_t {
  uint64_t alarm_count, reload_count;
  struct { bool auto_reload_on_alarm; } flags;
};
int gptimer_new_timer(const gptimer_config_t*, gptimer_handle_t*);
int gptimer_register_event_callbacks(gptimer_handle_t, const gptimer_event_callbacks_t*, void*);
int gptimer_set_alarm_action(gptimer_handle_t, const gptimer_alarm_config_t*);
int gptimer_enable(gptimer_handle_t);
int gptimer_start(gptimer_handle_t);
int gptimer_stop(gptimer_handle_t);
int gptimer_disable(gptimer_handle_t);
int gptimer_del_timer(gptimer_handle_t);

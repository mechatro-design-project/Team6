#pragma once
using gpio_num_t = int;
constexpr int GPIO_MODE_OUTPUT = 1, GPIO_MODE_INPUT = 2, GPIO_MODE_INPUT_OUTPUT_OD = 3;
constexpr int GPIO_FLOATING = 0, GPIO_PULLUP_ONLY = 1, GPIO_INTR_ANYEDGE = 3;
constexpr int ESP_OK = 0, ESP_ERR_INVALID_STATE = 1;
int gpio_set_level(gpio_num_t pin, int level);
int gpio_set_direction(gpio_num_t pin, int mode);
int gpio_set_pull_mode(gpio_num_t pin, int mode);
int gpio_install_isr_service(int flags);
int gpio_set_intr_type(gpio_num_t pin, int type);
int gpio_isr_handler_add(gpio_num_t pin, void (*handler)(void*), void* arg);
int gpio_isr_handler_remove(gpio_num_t pin);

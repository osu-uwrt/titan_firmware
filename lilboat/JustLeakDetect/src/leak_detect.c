#include "pico/stdlib.h"

bool check_leak_detect_wetness() {
    return (gpio_get(LEAK_DETECT_PIN) > 0);
}

void initialize_leak_detection() {
    gpio_init(LEAK_DETECT_PIN);
    gpio_set_dir(LEAK_DETECT_PIN, GPIO_IN);
}

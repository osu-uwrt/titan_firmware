#pragma once
#include <stdbool.h>

/**
 * @brief reads the GPIO pin corresponding to the leak sensor and returns its state
 *
 * @return true if a leak is detected
 * @return false if a leak is not detected
 */
bool check_leak_detect_wetness(void);

/**
 * @brief initializes the GPIO input pin for leak detection
 *
 */
void initialize_leak_detection(void);

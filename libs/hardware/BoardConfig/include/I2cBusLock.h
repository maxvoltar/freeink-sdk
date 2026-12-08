#pragma once
// The main loop and the firmware's render task both use the I2C helpers (input polling there,
// the battery gauge here). Two transfers in flight at once fail with ESP_ERR_INVALID_STATE, so
// every helper holds this lock for one complete transfer. Recursive: helpers may nest.
//
// The Metalio boards enable it (see metalio::ensureBooted() and metalioplus::ensureBooted()),
// and EEGO A4 enables it before its touch controller boots in a background task; on every
// other board it does nothing until it has been tested there.
#if defined(ESP_PLATFORM) && (FREEINK_DEVICE_METALIO_EINK4 || FREEINK_DEVICE_METALIO_EINK4_PLUS || FREEINK_DEVICE_EEGO_A4)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#endif

namespace freeink {

#if defined(ESP_PLATFORM) && (FREEINK_DEVICE_METALIO_EINK4 || FREEINK_DEVICE_METALIO_EINK4_PLUS || FREEINK_DEVICE_EEGO_A4)
inline bool& i2cBusLockEnabled() {
  static bool enabled = false;
  return enabled;
}

// Call before any second task uses I2C.
inline void enableI2cBusLock() { i2cBusLockEnabled() = true; }

inline SemaphoreHandle_t i2cBusMutex() {
  static StaticSemaphore_t storage;
  static const SemaphoreHandle_t mutex = xSemaphoreCreateRecursiveMutexStatic(&storage);
  return mutex;
}

class I2cBusLock {
 public:
  // Run the holder at epdiy's feed-task priority so a refresh cannot leave it descheduled mid-transfer;
  // the base priority is restored after.
  I2cBusLock() : held_(i2cBusLockEnabled()) {
    if (!held_) return;
    // Base, not effective, priority: restoring an inherited one would make it permanent.
    TaskStatus_t status;
    vTaskGetInfo(nullptr, &status, pdFALSE, eRunning);
    savedPriority_ = status.uxBasePriority;
    vTaskPrioritySet(nullptr, configMAX_PRIORITIES - 1);
    xSemaphoreTakeRecursive(i2cBusMutex(), portMAX_DELAY);
  }
  ~I2cBusLock() {
    if (!held_) return;
    xSemaphoreGiveRecursive(i2cBusMutex());
    vTaskPrioritySet(nullptr, savedPriority_);
  }
  I2cBusLock(const I2cBusLock&) = delete;
  I2cBusLock& operator=(const I2cBusLock&) = delete;

 private:
  const bool held_;
  UBaseType_t savedPriority_ = 0;
};
#else
inline void enableI2cBusLock() {}

// User-provided members keep guard variables "used".
class I2cBusLock {
 public:
  I2cBusLock() {}
  ~I2cBusLock() {}
};
#endif

}  // namespace freeink

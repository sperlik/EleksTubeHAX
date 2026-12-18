#include "NetLock.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

static SemaphoreHandle_t netMutex = nullptr;
static portMUX_TYPE createMux = portMUX_INITIALIZER_UNLOCKED;

static SemaphoreHandle_t mutex()
{
  if (!netMutex)
  {
    SemaphoreHandle_t m = xSemaphoreCreateMutex(); // created outside the critical section (allocates)
    portENTER_CRITICAL(&createMux);
    if (!netMutex)
    {
      netMutex = m;
      m = nullptr;
    }
    portEXIT_CRITICAL(&createMux);
    if (m)
      vSemaphoreDelete(m); // another task was faster
  }
  return netMutex;
}

bool netLockTake(uint32_t timeoutMs)
{
  SemaphoreHandle_t m = mutex();
  return m && xSemaphoreTake(m, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
}

void netLockGive()
{
  if (netMutex)
    xSemaphoreGive(netMutex);
}

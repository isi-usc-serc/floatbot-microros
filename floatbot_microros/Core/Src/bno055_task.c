#include "bno055_task.h"

/* USER CODE BEGIN Header_StartImuReadTask */
/**
* @brief Function implementing the imuReadTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartImuReadTask */
void StartImuReadTask(void *argument)
{
  /* USER CODE BEGIN StartImuReadTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartImuReadTask */
}

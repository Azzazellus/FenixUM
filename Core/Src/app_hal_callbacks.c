#include "app_motion.h"

#include "tim.h"

void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM3) {
    app_motion_on_tim_oc(htim->Channel);
  }
}

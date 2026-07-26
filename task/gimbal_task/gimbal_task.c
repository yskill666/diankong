#include "gimbal_task.h"

#include "gimbal_control.h"

#include "FreeRTOS.h"
#include "task.h"

#include "dr16.h"
#include "main.h"

extern DR16_t *dr16;

/**
 * @brief 摇杆归一化指令到目标 RPM 的默认缩放。
 *
 * 右摇杆 |1.0| 约对应此速度（RPM），GM6020 直驱无减速比，建议实车标定。
 */
#define GIMBAL_COMMAND_SCALE (200.0f)

volatile err_t gimbal_status = PENDING;

/**
 * @brief 云台任务
 * @details 在任务循环中完成快照读取、通用输入映射与控制周期调用。
 *
 * 右拨杆 sw_r 模式（仅影响 enable）：
 * - CMD_SW_UP：安全失能（enable=false）
 * - CMD_SW_MID：正常控制
 * - CMD_SW_DOWN：正常控制
 * - 其它/非法：失能
 *
 * 右摇杆控制云台转速：
 * - ch.r.x：偏航 yaw（左右旋转）
 * - ch.r.y：俯仰 pitch（上下倾斜）
 */
void gimbal_task(void *argument)
{
  (void)argument;

  for (;;)
  {
    cmd_rc_t command = {0};
    bool remote_online = false;

    if (dr16 != NULL)
    {
      const err_t snapshot_result =
          DR16_GetSnapshot(dr16, &command, &remote_online);
      if (snapshot_result != OK)
      {
        remote_online = false;
      }
    }

    /* 默认安全：仅 MID/DOWN 使能 */
    bool enable = false;
    if (remote_online)
    {
      switch (command.sw_r)
      {
        case CMD_SW_UP:
          enable = false;
          break;
        case CMD_SW_MID:
          enable = true;
          break;
        case CMD_SW_DOWN:
          enable = true;
          break;
        default:
          enable = false;
          break;
      }
    }

    const gimbal_control_input_t input = {
        .yaw_speed_rpm = command.ch.r.x * GIMBAL_COMMAND_SCALE,
        .pitch_speed_rpm = -command.ch.r.y * GIMBAL_COMMAND_SCALE,
        .enable = enable,
        .source_online = remote_online,
    };
    gimbal_status = gimbal_control_step(&input, HAL_GetTick());

    vTaskDelay(pdMS_TO_TICKS(2U));
  }
}

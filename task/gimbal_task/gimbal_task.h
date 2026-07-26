#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H

#include "comp_cmd.h"

/* 云台任务最近一次控制/初始化状态（便于调试与联调观察） */
extern volatile err_t gimbal_status;

void gimbal_task(void *argument);

#endif /* GIMBAL_TASK_H */

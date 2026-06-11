#ifndef __ROBOT_STATE_HPP
#define __ROBOT_STATE_HPP

typedef enum{
    TASK_RUNNING,
    TASK_FINISH,
}State_Return_enum;
typedef enum{
    STOP,
    BANLANCE,
    POINT,
    REMOTE,
    REMOTE_TURN_720,
    POINT_TURN_720,
}Robot_State_enum;
typedef enum{
    P_IDLE,
    P_TASK_ROTATION,
    P_RODE,
}POINT_State_enum;
typedef enum{
    R_IDLE,
    R_TASK_ROTATION,
}REMOTE_State_enum;

extern Robot_State_enum State;
extern POINT_State_enum Point_State;
extern REMOTE_State_enum Remote_State;

#endif
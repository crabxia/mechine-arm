#include "ctrl.h"
//位置控制模式，设置机械臂的初始位置
void arm_reset(void)
{
                                //目标位置
    // Emm_V5_Pos_Control(1, 0, 20, 0, 3200, 0, 0);
    // delay_ms(20);
    // Emm_V5_Pos_Control(2, 0, 20, 0, 3200, 0, 0);
    // delay_ms(20);
    // Emm_V5_Pos_Control(3, 0, 20, 0, 3200, 0, 0);
    // delay_ms(20);
    // Emm_V5_Pos_Control(4, 0, 20, 0, 3200, 0, 0);
    // delay_ms(20);
    // Emm_V5_Synchronous_motion(0);
    Emm_V5_Pos_Control(4, 0, 20, 0, 3200, 0, 0);
}

void calculate_step()
{

}
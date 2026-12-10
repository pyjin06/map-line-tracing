#include "controller_host.c"

SIM_EXPORT void sim_test_drive(uint32_t ms, int left, int right, int *applied) {
    mock_tick=1000U+ms;
    drive(left,right);
    applied[4]=0;
    applied[0]=pwm(&htim8,TIM_CHANNEL_2,TIM_CHANNEL_1,&applied[4]);
    applied[1]=pwm(&htim8,TIM_CHANNEL_4,TIM_CHANNEL_3,&applied[4]);
    applied[2]=pwm(&htim1,TIM_CHANNEL_1,TIM_CHANNEL_2,&applied[4]);
    applied[3]=pwm(&htim1,TIM_CHANNEL_3,TIM_CHANNEL_4,&applied[4]);
}

#ifdef OPTIMIZE33
SIM_EXPORT void sim_configure(const int *v) {
    adaptive_profile=(Adaptive33){v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10]};
}
#endif

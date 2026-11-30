#pragma once
// Hardware-in-the-Loop Digital Twin Pinout (Board A = DUT, Board B = SIM)

#define AGV_PIN_MOT_L_A   4
#define AGV_PIN_MOT_L_B   2
#define AGV_PIN_MOT_R_A   12
#define AGV_PIN_MOT_R_B   13
#define AGV_PIN_ENC_L     19
#define AGV_PIN_ENC_R     18
#define AGV_PIN_US_TRIG   27
#define AGV_PIN_US_ECHO   26
#define AGV_PIN_LINE_L    34
#define AGV_PIN_LINE_M    32
#define AGV_PIN_LINE_R    35
#define AGV_PIN_BTN_T1    5
#define AGV_PIN_BTN_T2    15
#define AGV_PIN_LED_FL    25
#define AGV_PIN_LED_FR    33
#define AGV_PIN_LED_RR    14
#define AGV_PIN_LED_RL    23

#define AGV_PWM_FREQ_HZ   2000
#define AGV_PWM_RES_BITS  10
#define AGV_WHEEL_DIAM_MM 65.0000f
#define AGV_WHEEL_BASE_MM 145.0000f
#define AGV_TICKS_PER_REV 40

#define SIM_LINE_L_OUT    16
#define SIM_LINE_M_OUT    32
#define SIM_LINE_R_OUT    17
#define SIM_BTN_T1_OUT    5
#define SIM_BTN_T2_OUT    15
#define SIM_ENC_L_OUT     19
#define SIM_ENC_R_OUT     18
#define SIM_US_TRIG_IN    27
#define SIM_US_ECHO_OUT   26
#define SIM_MOT_LA_IN     4
#define SIM_MOT_LB_IN     2
#define SIM_MOT_RA_IN     12
#define SIM_MOT_RB_IN     13
#define SIM_LED_FL_IN     25
#define SIM_LED_FR_IN     33
#define SIM_LED_RR_IN     14
#define SIM_LED_RL_IN     23

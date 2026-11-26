#pragma once
#include "driver/gpio.h"

// Encoder em Quadratura (PCNT)
#define PIN_ENC_A           GPIO_NUM_18
#define PIN_ENC_B           GPIO_NUM_19

// Ponte H DRV8833 (LEDC + GPIO)
#define PIN_HB_IN1          GPIO_NUM_26
#define PIN_HB_IN2          GPIO_NUM_27
#define PIN_HB_ULT          GPIO_NUM_23  // nFAULT (ativo em nível baixo)
#define PIN_HB_NSLP         GPIO_NUM_NC  // EEP ligado em 3,3V no esquemático

// Interface Local (ADC1 + Botões)
#define PIN_POT_ADC         GPIO_NUM_34  // ADC1_CH6
#define PIN_BTN_SH          GPIO_NUM_32  // Sentido Horário
#define PIN_BTN_SAH         GPIO_NUM_33  // Sentido Anti-Horário

// Display OLED (I2C)
#define PIN_I2C_SDA         GPIO_NUM_21
#define PIN_I2C_SCL         GPIO_NUM_22
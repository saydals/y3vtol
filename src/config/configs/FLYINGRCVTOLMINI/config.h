/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#define FC_TARGET_MCU     STM32F405

#define BOARD_NAME        FLYINGRCVTOLMINI
#define MANUFACTURER_ID   FLYINGRC

#define USE_GYRO
#define USE_GYRO_SPI_ICM42605
#define USE_GYRO_SPI_ICM42688P
#define USE_ACCGYRO_BMI270
#define USE_ACC
#define USE_ACC_SPI_ICM42605
#define USE_ACC_SPI_ICM42688P

#define USE_BARO
#define USE_BARO_DPS310
#define BARO_I2C_INSTANCE       I2CDEV_1
#define MAG_I2C_INSTANCE        I2CDEV_1

#define USE_I2C_PULLUP
#define I2C1_SCL_PIN            PB8
#define I2C1_SDA_PIN            PB7

#define USE_MAX7456
#define MAX7456_SPI_CS_PIN      PB12
#define MAX7456_SPI_INSTANCE    SPI1

#define USE_FLASH
#define USE_FLASH_M25P16
#define FLASH_CS_PIN            PC13
#define FLASH_SPI_INSTANCE      SPI2
#define DEFAULT_BLACKBOX_DEVICE BLACKBOX_DEVICE_FLASH

#define BEEPER_PIN              PB9
#define BEEPER_INVERTED

#define MOTOR1_PIN              PC9
#define MOTOR2_PIN              PB1
#define MOTOR3_PIN              PC8
#define SERVO1_PIN              PB15
#define SERVO2_PIN              PA8
#define SERVO3_PIN              PB11
#define SERVO4_PIN              PB10

#define UART1_TX_PIN            PA9
#define UART1_RX_PIN            PA10
#define UART2_TX_PIN            PA2
#define UART2_RX_PIN            PA3
#define UART4_TX_PIN            PA0
#define UART4_RX_PIN            PA1
#define UART5_TX_PIN            PC12
#define UART5_RX_PIN            PD2

#define LED0_PIN                PA14
#define LED1_PIN                PA13

#define SPI1_SCK_PIN            PA5
#define SPI1_SDI_PIN            PB4
#define SPI1_SDO_PIN            PA7
#define SPI2_SCK_PIN            PB13
#define SPI2_SDI_PIN            PC2
#define SPI2_SDO_PIN            PC3

#define ADC_VBAT_PIN            PC4
#define ADC_RSSI_PIN            PB0
#define ADC_EXTERNAL1_PIN       PC0
#define ADC1_DMA_OPT            1

#define DEFAULT_VOLTAGE_METER_SOURCE    VOLTAGE_METER_ADC
#define DEFAULT_VOLTAGE_METER_SCALE     210

#define PINIO1_PIN              PA4
#define PINIO1_BOX              40
#define PINIO2_PIN              PB5
#define PINIO2_BOX              41

#define GYRO_1_EXTI_PIN         PC15
#define GYRO_1_CS_PIN           PC14
#define GYRO_1_SPI_INSTANCE     SPI1
#define GYRO_1_ALIGN            CW270_DEG_FLIP

#define SYSTEM_HSE_MHZ          8

#define SERIALRX_UART           SERIAL_PORT_USART2
#define DEFAULT_RX_FEATURE      FEATURE_RX_SERIAL
#define DEFAULT_FEATURES        (FEATURE_TELEMETRY)

// Verified STM32F405 1-based timer occurrence indices (3-motor Y3 VTOL layout on FlyingRCF4mini)
//   PC9  idx 2 -> TIM8 CH4  (MOTOR 1 - Front Right)
//   PB1  idx 2 -> TIM3 CH4  (MOTOR 2 - Front Left, repurposed LED pad)
//   PC8  idx 2 -> TIM8 CH3  (MOTOR 3 - Rear Tail)
//   PB15 idx 1 -> TIM1 CH3N (SERVO 1 - Tilt Right)
//   PA8  idx 1 -> TIM1 CH1  (SERVO 2 - Tilt Left)
//   PB11 idx 1 -> TIM2 CH4  (SERVO 3 - Aileron)
//   PB10 idx 1 -> TIM2 CH3  (SERVO 4 - Elevator)
//   PB9  idx 2 -> TIM11 CH1 (BEEPER)
#define TIMER_PIN_MAPPING \
    TIMER_PIN_MAP( 0, MOTOR1_PIN, 2,  0) \
    TIMER_PIN_MAP( 1, MOTOR2_PIN, 2,  0) \
    TIMER_PIN_MAP( 2, MOTOR3_PIN, 2,  0) \
    TIMER_PIN_MAP( 3, SERVO1_PIN, 1, -1) \
    TIMER_PIN_MAP( 4, SERVO2_PIN, 1, -1) \
    TIMER_PIN_MAP( 5, SERVO3_PIN, 1, -1) \
    TIMER_PIN_MAP( 6, SERVO4_PIN, 1, -1) \
    TIMER_PIN_MAP( 7, BEEPER_PIN, 2, -1)

// ELRS 4.0 / CRSF V3 support for LQI and TX Power
#define USE_CRSF_V3
#define USE_CRSF_LINK_STATISTICS
#define USE_RX_LINK_QUALITY_INFO
#define USE_RX_LINK_UPLINK_POWER

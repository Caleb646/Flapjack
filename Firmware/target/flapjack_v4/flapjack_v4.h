#ifndef TARGETS_BOARDS_FLAPJACK_V4_H
#define TARGETS_BOARDS_FLAPJACK_V4_H

/*
 * Flapjack V4: one STM32H743IIT6 board on the V4 power board. Pins are from
 * Design/V3/pinmap.md with the V4 changes in Design/V4/plan.md, "Pin changes
 * from V3". Peripherals whose V4 driver does not exist yet are left out on
 * purpose (Design/V4/firmware_changes.md):
 *
 * - Magnetometer: the IST8310 is on I2C2. MAG_SPI_BUS_ID must stay undefined
 *   until its driver lands, because the MMC5983 driver would drive PF4 as a chip
 *   select, and PF4 is the IST8310's reset.
 * - Baro: a BMP581 on SPI5 (PF6-PF10). The BMP390 driver must not talk to it.
 * - Flash: a W25Q128JV NOR on SPI2 (PI0-PI3); the flash driver is NAND-only.
 */

#define BOARD_NAME             "flapjack_v4"

#define TIMER_5_ENABLED        1U
#define TIMER_5_INSTANCE       TIM5
#define TIMER_5_AF             GPIO_AF2_TIM5

#define TIMER_8_ENABLED        1U
#define TIMER_8_INSTANCE       TIM8
#define TIMER_8_AF             GPIO_AF3_TIM8

#define TIMER_12_ENABLED       1U
#define TIMER_12_INSTANCE      TIM12
#define TIMER_12_AF            GPIO_AF2_TIM12

// S1 header, left motor tilt
#define SERVO_1_ENABLED        1U
#define SERVO_1_GPIO_PORT      GPIOA
#define SERVO_1_GPIO_PIN       GPIO_PIN_0
#define SERVO_1_TIMER          TIMER_5
#define SERVO_1_CHANNEL        TIM_CHANNEL_1

// S2 header, right motor tilt
#define SERVO_2_ENABLED        1U
#define SERVO_2_GPIO_PORT      GPIOC
#define SERVO_2_GPIO_PIN       GPIO_PIN_6
#define SERVO_2_TIMER          TIMER_8
#define SERVO_2_CHANNEL        TIM_CHANNEL_1

#define MOTOR_1_ENABLED        1U
#define MOTOR_1_GPIO_PORT      GPIOH
#define MOTOR_1_GPIO_PIN       GPIO_PIN_6
#define MOTOR_1_TIMER          TIMER_12
#define MOTOR_1_CHANNEL        TIM_CHANNEL_1

#define MOTOR_2_ENABLED        1U
#define MOTOR_2_GPIO_PORT      GPIOH
#define MOTOR_2_GPIO_PIN       GPIO_PIN_9
#define MOTOR_2_TIMER          TIMER_12
#define MOTOR_2_CHANNEL        TIM_CHANNEL_2

#define SPI_1_ENABLED          1U
#define SPI_1_SCK_GPIO_PORT    GPIOA
#define SPI_1_SCK_GPIO_PIN     GPIO_PIN_5
#define SPI_1_MISO_GPIO_PORT   GPIOA
#define SPI_1_MISO_GPIO_PIN    GPIO_PIN_6
#define SPI_1_MOSI_GPIO_PORT   GPIOA
#define SPI_1_MOSI_GPIO_PIN    GPIO_PIN_7
#define SPI_1_AF               GPIO_AF5_SPI1
#define SPI_1_MAX_SCK_HZ       10000000U

#define IMU_ENABLED            1U
#define IMU_SPI_BUS_ID         eSPI_1_BUS_ID
#define IMU_SPI_NSS_GPIO_PORT  GPIOC
#define IMU_SPI_NSS_GPIO_PIN   GPIO_PIN_4
// BMI323 INT1, data ready (EXTI5). See IMU_INT_GPIO_PIN in flapjack_v1.h for the line rule.
#define IMU_INT_ENABLED        1U
#define IMU_INT_GPIO_PORT      GPIOC
#define IMU_INT_GPIO_PIN       GPIO_PIN_5
/*
 * NOT MEASURED on V4. V1's value, which is only right if the BMI323 sits on this
 * board as it did on V1. Measure both alignments on the first board, as for V1,
 * before arming (production_review.md item 65).
 */
#define IMU_ALIGN              eALIGN_FLIP_CW0
// Unused until the IST8310 driver exists; needed by devices/mag.c. Not measured.
#define MAG_ALIGN              eALIGN_FLIP_CW0

#define UART_1_ENABLED         1U
#define UART_1_INSTANCE        USART1
#define UART_1_TX_GPIO_PORT    GPIOB
#define UART_1_TX_GPIO_PIN     GPIO_PIN_14
#define UART_1_RX_GPIO_PORT    GPIOB
#define UART_1_RX_GPIO_PIN     GPIO_PIN_15
#define UART_1_AF              GPIO_AF4_USART1

#define UART_2_ENABLED         1U
#define UART_2_INSTANCE        USART2
#define UART_2_TX_GPIO_PORT    GPIOD
#define UART_2_TX_GPIO_PIN     GPIO_PIN_5
#define UART_2_RX_GPIO_PORT    GPIOD
#define UART_2_RX_GPIO_PIN     GPIO_PIN_6
#define UART_2_AF              GPIO_AF7_USART2

// Moved from V1's PB10/PB11: the ROM bootloader listens on PB11.
#define UART_3_ENABLED         1U
#define UART_3_INSTANCE        USART3
#define UART_3_TX_GPIO_PORT    GPIOD
#define UART_3_TX_GPIO_PIN     GPIO_PIN_8
#define UART_3_RX_GPIO_PORT    GPIOD
#define UART_3_RX_GPIO_PIN     GPIO_PIN_9
#define UART_3_AF              GPIO_AF7_USART3

// USART1, reached through J5's virtual COM port pins.
#define SERIAL_LINK_ENABLED    1U
#define SERIAL_LINK_UART       UART_1
#define SERIAL_LINK_BAUD_RATE  460800U

#define RX_ENABLED             1U
#define RX_UART                UART_3
#define RX_BAUD_RATE           416666U

#define GPS_ENABLED            1U
#define GPS_UART               UART_2
#define GPS_BAUD_RATE          38400U

#endif

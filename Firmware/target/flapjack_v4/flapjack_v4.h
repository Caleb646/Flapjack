#ifndef TARGETS_BOARDS_FLAPJACK_V4_H
#define TARGETS_BOARDS_FLAPJACK_V4_H

/*
 * Flapjack V4: one STM32H743IIT6 board on the V4 power board. Pins are from
 * Design/V3/pinmap.md with the V4 changes in Design/V4/plan.md, "Pin changes
 * from V3". PF4, which was V1's mag chip select, is the IST8310's reset here
 * and must stay undriven: its pull-up keeps the part running.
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

#define SPI_2_ENABLED          1U
#define SPI_2_SCK_GPIO_PORT    GPIOI
#define SPI_2_SCK_GPIO_PIN     GPIO_PIN_1
#define SPI_2_MISO_GPIO_PORT   GPIOI
#define SPI_2_MISO_GPIO_PIN    GPIO_PIN_2
#define SPI_2_MOSI_GPIO_PORT   GPIOI
#define SPI_2_MOSI_GPIO_PIN    GPIO_PIN_3
#define SPI_2_AF               GPIO_AF5_SPI2
#define SPI_2_MAX_SCK_HZ       50000000U // W25Q128JV Read Data (0x03)

#define SPI_5_ENABLED          1U
#define SPI_5_SCK_GPIO_PORT    GPIOF
#define SPI_5_SCK_GPIO_PIN     GPIO_PIN_7
#define SPI_5_MISO_GPIO_PORT   GPIOF
#define SPI_5_MISO_GPIO_PIN    GPIO_PIN_8
#define SPI_5_MOSI_GPIO_PORT   GPIOF
#define SPI_5_MOSI_GPIO_PIN    GPIO_PIN_9
#define SPI_5_AF               GPIO_AF5_SPI5
#define SPI_5_MAX_SCK_HZ       10000000U // BMP581 12 MHz

// BATT_SCL / BATT_SDA; the FC carries the 2.2 kOhm pull-ups.
#define I2C_2_ENABLED          1U
#define I2C_2_SCL_GPIO_PORT    GPIOF
#define I2C_2_SCL_GPIO_PIN     GPIO_PIN_1
#define I2C_2_SDA_GPIO_PORT    GPIOF
#define I2C_2_SDA_GPIO_PIN     GPIO_PIN_0
#define I2C_2_AF               GPIO_AF4_I2C2

#define BMI323_SPI_BUS_ID      eSPI_1_BUS_ID
#define BMI323_NSS_GPIO_PORT   GPIOC
#define BMI323_NSS_GPIO_PIN    GPIO_PIN_4
// BMI323 INT1, data ready (EXTI5). See BMI323_INT_GPIO_PIN in flapjack_v1.h for the line rule.
#define BMI323_INT_GPIO_PORT   GPIOC
#define BMI323_INT_GPIO_PIN    GPIO_PIN_5
/*
 * NOT MEASURED on V4. V1's value, which is only right if the BMI323 sits on this
 * board as it did on V1. Measure both alignments on the first board, as for V1,
 * before arming (production_review.md item 65).
 */
#define BMI323_ALIGN           eALIGN_FLIP_CW0
#define IST8310_I2C_BUS_ID     eI2C_2_BUS_ID
#define IST8310_I2C_ADDRESS    0x0CU // CAD0 and CAD1 strapped to GND
// IST8310 DRDY (EXTI3).
#define IST8310_INT_GPIO_PORT  GPIOF
#define IST8310_INT_GPIO_PIN   GPIO_PIN_3
// NOT MEASURED. A placeholder until the first board is tilted on the bench, as BMI323_ALIGN.
#define IST8310_ALIGN          eALIGN_FLIP_CW0

#define BMP581_SPI_BUS_ID      eSPI_5_BUS_ID
#define BMP581_NSS_GPIO_PORT   GPIOF
#define BMP581_NSS_GPIO_PIN    GPIO_PIN_6
// BMP581 INT (EXTI10).
#define BMP581_INT_GPIO_PORT   GPIOF
#define BMP581_INT_GPIO_PIN    GPIO_PIN_10

// W25Q128JV NOR. /WP and /HOLD are pulled up on the board.
#define EXT_FLASH_SPI_BUS_ID        eSPI_2_BUS_ID
#define EXT_FLASH_SPI_NSS_GPIO_PORT GPIOI
#define EXT_FLASH_SPI_NSS_GPIO_PIN  GPIO_PIN_0

// Status LEDs, by colour (D1-D3). The schematic still calls them LED_CM7, LED_CM4
// and LED_FAULT, from V3's dual core.
#define LED_GREEN_GPIO_PORT    GPIOE
#define LED_GREEN_GPIO_PIN     GPIO_PIN_3
#define LED_BLUE_GPIO_PORT     GPIOE
#define LED_BLUE_GPIO_PIN      GPIO_PIN_4
#define LED_RED_GPIO_PORT      GPIOI
#define LED_RED_GPIO_PIN       GPIO_PIN_9

// TPS2553 /FAULT for +5V_EXT: open drain, active low, R143 pull-up (EXTI15).
#define EXT_FAULT_GPIO_PORT    GPIOH
#define EXT_FAULT_GPIO_PIN     GPIO_PIN_15

// INA226 on the power board, sharing I2C2 with the mag.
#define INA226_I2C_BUS_ID      eI2C_2_BUS_ID
#define INA226_I2C_ADDRESS     0x40U // A0 and A1 to GND
// Shunt tolerance correction. 1.0 until a bench current reading against a meter sets it.
#define INA226_CURRENT_TRIM    1.0F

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

// J3 TELEM, the WiFi bridge. CTS is the FC's input, from the bridge's RTS.
#define UART_6_ENABLED         1U
#define UART_6_INSTANCE        USART6
#define UART_6_TX_GPIO_PORT    GPIOG
#define UART_6_TX_GPIO_PIN     GPIO_PIN_14
#define UART_6_RX_GPIO_PORT    GPIOG
#define UART_6_RX_GPIO_PIN     GPIO_PIN_9
#define UART_6_CTS_GPIO_PORT   GPIOG
#define UART_6_CTS_GPIO_PIN    GPIO_PIN_15
#define UART_6_RTS_GPIO_PORT   GPIOG
#define UART_6_RTS_GPIO_PIN    GPIO_PIN_8
#define UART_6_AF              GPIO_AF7_USART6

// USB-C: OTG FS (drivers/usb). The only pins any H7 has for its data lines.
#define USB_ENABLED            1U
#define USB_DM_GPIO_PORT       GPIOA
#define USB_DM_GPIO_PIN        GPIO_PIN_11
#define USB_DP_GPIO_PORT       GPIOA
#define USB_DP_GPIO_PIN        GPIO_PIN_12
#define USB_AF                 GPIO_AF10_OTG2_FS

// USART1, reached through J5's virtual COM port pins.
#define GCS_UART       UART_1
#define GCS_BAUD_RATE  460800U

// A second gcs link on J3. 460800 to match the bridge's DroneBridge setting
// (wifi_telemetry_plan.md); a 15 kB/s radio gains nothing from more.
#define GCS_TELEM_UART       UART_6
#define GCS_TELEM_BAUD_RATE  460800U
// A third on the USB-C port: CDC on OTG FS (drivers/usb).
#define GCS_USB              1U

#define RX_ENABLED             1U
#define RX_UART                UART_3
#define RX_BAUD_RATE           416666U

#define UBLOX_UART_BUS_ID      eUART_2_BUS_ID
#define UBLOX_BAUD_RATE        38400U

#endif

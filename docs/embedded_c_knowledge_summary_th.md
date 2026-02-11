# สรุปองค์ความรู้ด้าน Embedded C สำหรับ IoT
## เอกสารเตรียมความพร้อมสำหรับนิสิตวิศวกรรมระบบสมองกลฝังตัว

> **วิชา:** Embedded C for IoT
> **สำหรับ:** นิสิตชั้นปีที่ 3-4 คณะวิศวกรรมศาสตร์
> **โปรเจคอ้างอิง:** PSoC Edge Sensor Hub IMU (BMI270 Motion Sensor)

---

## สารบัญ

1. [ภาพรวมโปรเจค](#1-ภาพรวมโปรเจค)
2. [องค์ความรู้พื้นฐานที่ต้องเตรียม](#2-องค์ความรู้พื้นฐานที่ต้องเตรียม)
3. [โครงสร้างโปรแกรม Embedded C](#3-โครงสร้างโปรแกรม-embedded-c)
4. [การจัดการ Peripheral](#4-การจัดการ-peripheral)
5. [Real-Time Operating System (RTOS)](#5-real-time-operating-system-rtos)
6. [การทำงานกับเซนเซอร์](#6-การทำงานกับเซนเซอร์)
7. [รูปแบบการเขียนโค้ดที่ดี](#7-รูปแบบการเขียนโค้ดที่ดี)
8. [Checklist เตรียมความพร้อมก่อนลงแล็บ](#8-checklist-เตรียมความพร้อมก่อนลงแล็บ)

---

## 1. ภาพรวมโปรเจค

### ฮาร์ดแวร์ที่ใช้
| รายการ | รายละเอียด |
|--------|------------|
| **บอร์ด** | PSE84 Evaluation Kit (EPC2) |
| **MCU** | ARM Cortex-M33 (CM33) + ARM Cortex-M55 (CM55) |
| **เซนเซอร์** | BMI270 6-axis IMU (Accelerometer + Gyroscope) |
| **การสื่อสาร** | I2C (เซนเซอร์), UART (Debug) |
| **RTOS** | FreeRTOS 10.6.2 |

### โครงสร้างไฟล์หลัก
```
proj_cm33_ns/
├── main.c                    ← จุดเริ่มต้นโปรแกรม
├── sensor_hub_daq_task.c     ← Task อ่านค่าเซนเซอร์
├── sensor_hub_daq_task.h     ← Header file
├── retarget_io_init.c        ← กำหนดค่า Debug UART
├── retarget_io_init.h
└── FreeRTOSConfig.h          ← กำหนดค่า RTOS
```

---

## 2. องค์ความรู้พื้นฐานที่ต้องเตรียม

### 2.1 ภาษา C พื้นฐาน

#### ชนิดข้อมูลแบบกำหนดขนาด (Fixed-width Integer Types)
ใน Embedded C เราใช้ชนิดข้อมูลที่กำหนดขนาดแน่นอนจาก `<stdint.h>`:

```c
int8_t    // 8-bit signed   (-128 ถึง 127)
uint8_t   // 8-bit unsigned (0 ถึง 255)
int16_t   // 16-bit signed  (-32,768 ถึง 32,767)
uint16_t  // 16-bit unsigned (0 ถึง 65,535)
int32_t   // 32-bit signed
uint32_t  // 32-bit unsigned
```

**ทำไมต้องใช้?** เพราะ `int` อาจมีขนาดต่างกันในแต่ละ platform แต่ `int32_t` มีขนาด 32-bit เสมอ

#### Pointer และ Structure
```c
// Structure สำหรับเก็บข้อมูลเซนเซอร์
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} sensor_data_t;

// การใช้ pointer กับ structure
void read_sensor(sensor_data_t *data) {
    data->x = read_x_axis();
    data->y = read_y_axis();
    data->z = read_z_axis();
}
```

### 2.2 Preprocessor Directives

#### Macros
```c
// ค่าคงที่
#define GRAVITY_EARTH   (9.80665f)
#define ACC_RANGE_2G    (2.0f)

// Macro แบบมี parameter
#define TASK_STACK_SIZE (2048u)
```

#### Conditional Compilation
```c
#ifdef COMPONENT_BSXLITE
    #include "sensor_hub_fusion.h"    // ใช้เมื่อเปิด fusion mode
#else
    #include "sensor_hub_daq_task.h"  // ใช้เมื่อเป็น data acquisition mode
#endif
```

**ประโยชน์:** สามารถ compile โค้ดต่างกันตาม configuration โดยไม่ต้องแก้โค้ด

### 2.3 Bit Manipulation

การทำงานกับ bit เป็นสิ่งจำเป็นใน Embedded:

```c
// Bit shift - ใช้สร้าง mask หรือคำนวณ
float half_scale = (float)(1u << (bit_width - 1u));
// ถ้า bit_width = 16, จะได้ 1 << 15 = 32768

// Bit mask ทั่วไป
#define BIT0    (1u << 0)   // 0x01
#define BIT1    (1u << 1)   // 0x02
#define BIT7    (1u << 7)   // 0x80

// ตั้งค่า bit
register |= BIT0;           // Set bit 0

// ล้าง bit
register &= ~BIT0;          // Clear bit 0

// สลับ bit
register ^= BIT0;           // Toggle bit 0

// ตรวจสอบ bit
if (register & BIT0) { }    // Check if bit 0 is set
```

---

## 3. โครงสร้างโปรแกรม Embedded C

### 3.1 ลำดับการ Initialize ระบบ

จาก `main.c`:

```c
int main(void)
{
    cy_rslt_t result;

    // ขั้นที่ 1: Initialize board และ peripheral
    result = cybsp_init();
    if(CY_RSLT_SUCCESS != result) {
        handle_app_error();  // หยุดถ้า init ไม่สำเร็จ
    }

    // ขั้นที่ 2: Setup C Library support (RTC)
    setup_clib_support();

    // ขั้นที่ 3: Setup Low-Power Timer
    setup_tickless_idle_timer();

    // ขั้นที่ 4: Initialize Debug UART
    init_retarget_io();

    // ขั้นที่ 5: Enable co-processor (CM55)
    Cy_SysEnableCM55(MXCM55, CM55_APP_BOOT_ADDR, CM55_BOOT_WAIT_TIME_USEC);

    // ขั้นที่ 6: Enable global interrupts
    __enable_irq();

    // ขั้นที่ 7: สร้าง RTOS Task
    result = create_sensor_hub_daq_task();
    if(CY_RSLT_SUCCESS != result) {
        handle_app_error();
    }

    // ขั้นที่ 8: เริ่ม RTOS Scheduler
    vTaskStartScheduler();

    // ถ้า scheduler return = error
    handle_app_error();
}
```

**หลักการสำคัญ:**
1. Initialize hardware ก่อนใช้งาน
2. ตรวจสอบผลลัพธ์ทุกขั้นตอน
3. Enable interrupt หลัง configure เสร็จ
4. RTOS Scheduler จะไม่ return (infinite loop ภายใน)

### 3.2 Hardware Abstraction Layer (HAL)

HAL คือ layer ที่แยก application code ออกจาก hardware-specific code:

```
┌─────────────────────────────┐
│     Application Code        │  ← โค้ดที่เราเขียน
├─────────────────────────────┤
│     HAL (Hardware           │  ← mtb_hal_i2c_t, mtb_hal_uart_t
│     Abstraction Layer)      │
├─────────────────────────────┤
│     Device Driver           │  ← Cy_SCB_I2C_Init, Cy_GPIO_Inv
├─────────────────────────────┤
│     Hardware Registers      │  ← หน่วยความจำของ peripheral
└─────────────────────────────┘
```

**ตัวอย่างการใช้ HAL:**
```c
// ประกาศ HAL object
static mtb_hal_i2c_t CYBSP_I2C_CONTROLLER_hal_obj;

// Initialize I2C ผ่าน low-level driver
Cy_SCB_I2C_Init(CYBSP_I2C_CONTROLLER_HW,
                &CYBSP_I2C_CONTROLLER_config,
                &CYBSP_I2C_CONTROLLER_context);

// Setup HAL wrapper
mtb_hal_i2c_setup(&CYBSP_I2C_CONTROLLER_hal_obj,
                  &CYBSP_I2C_CONTROLLER_hal_config,
                  &CYBSP_I2C_CONTROLLER_context,
                  NULL);

// ใช้งานผ่าน HAL (portable code)
mtb_bmi270_init_i2c(&bmi270,
                    &CYBSP_I2C_CONTROLLER_hal_obj,
                    MTB_BMI270_ADDRESS_DEFAULT);
```

---

## 4. การจัดการ Peripheral

### 4.1 GPIO (General Purpose Input/Output)

ใช้ควบคุม LED หรืออ่านค่าจากปุ่ม:

```c
// Toggle LED (สลับสถานะ)
Cy_GPIO_Inv(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);

// เขียนค่าตรงๆ
Cy_GPIO_Write(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN, 1);  // ON
Cy_GPIO_Write(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN, 0);  // OFF

// อ่านค่า
uint32_t value = Cy_GPIO_Read(CYBSP_BUTTON_PORT, CYBSP_BUTTON_PIN);
```

### 4.2 I2C (Inter-Integrated Circuit)

โปรโตคอลสื่อสารแบบ 2 สาย (SDA, SCL) สำหรับเชื่อมต่อเซนเซอร์:

```c
// ขั้นตอนการ initialize I2C
cy_stc_scb_i2c_context_t CYBSP_I2C_CONTROLLER_context;

// 1. Initialize I2C peripheral
initStatus = Cy_SCB_I2C_Init(CYBSP_I2C_CONTROLLER_HW,
                             &CYBSP_I2C_CONTROLLER_config,
                             &CYBSP_I2C_CONTROLLER_context);

// 2. Enable I2C
Cy_SCB_I2C_Enable(CYBSP_I2C_CONTROLLER_HW);

// 3. Setup HAL สำหรับใช้กับ library
mtb_hal_i2c_setup(&CYBSP_I2C_CONTROLLER_hal_obj,
                  &CYBSP_I2C_CONTROLLER_hal_config,
                  &CYBSP_I2C_CONTROLLER_context,
                  NULL);
```

**คำศัพท์สำคัญ:**
- **Master:** ตัวควบคุม (MCU)
- **Slave:** อุปกรณ์ที่ถูกควบคุม (เซนเซอร์)
- **Address:** ที่อยู่ของ slave (เช่น `MTB_BMI270_ADDRESS_DEFAULT`)

### 4.3 UART (Universal Asynchronous Receiver-Transmitter)

ใช้สำหรับ debug output (printf):

```c
// Initialize UART
Cy_SCB_UART_Init(CYBSP_DEBUG_UART_HW,
                 &CYBSP_DEBUG_UART_config,
                 &DEBUG_UART_context);

// หลังจาก init แล้วสามารถใช้ printf() ได้
printf("Accelerometer: x:%9.6f, y:%9.6f, z:%9.6f\n", x, y, z);

// รอให้ส่งข้อมูลเสร็จ
while(!(Cy_SCB_UART_IsTxComplete(CYBSP_DEBUG_UART_HW))) {};
```

### 4.4 Interrupt

การตอบสนองต่อเหตุการณ์ทันที:

```c
// 1. กำหนด configuration structure
cy_stc_sysint_t lptimer_intr_cfg = {
    .intrSrc = CYBSP_CM33_LPTIMER_0_IRQ,    // แหล่ง interrupt
    .intrPriority = APP_LPTIMER_INTERRUPT_PRIORITY  // ลำดับความสำคัญ (1 = สูงสุด)
};

// 2. สร้าง Interrupt Service Routine (ISR)
static void lptimer_interrupt_handler(void)
{
    mtb_hal_lptimer_process_interrupt(&lptimer_obj);
}

// 3. Initialize และ register ISR
Cy_SysInt_Init(&lptimer_intr_cfg, lptimer_interrupt_handler);

// 4. Enable interrupt ใน NVIC
NVIC_EnableIRQ(lptimer_intr_cfg.intrSrc);

// 5. Enable global interrupt
__enable_irq();
```

**ข้อควรระวัง:**
- ISR ควรทำงานสั้นที่สุด
- ไม่ควรใช้ printf() หรือ blocking function ใน ISR
- ใช้ `volatile` กับตัวแปรที่แชร์ระหว่าง ISR กับ main code

---

## 5. Real-Time Operating System (RTOS)

### 5.1 ทำไมต้องใช้ RTOS?

| แบบไม่มี RTOS (Bare-metal) | แบบมี RTOS |
|---------------------------|-----------|
| ใช้ while(1) loop เดียว | หลาย Task ทำงานพร้อมกัน |
| จัดลำดับงานเอง | Scheduler จัดลำดับให้ |
| Blocking = หยุดทั้งระบบ | Blocking = หยุดแค่ Task นั้น |
| เหมาะกับงานง่ายๆ | เหมาะกับงานซับซ้อน |

### 5.2 การสร้าง Task

```c
// กำหนดค่าใน header file
#define TASK_SENSOR_HUB_DAQ_PRIORITY    (configMAX_PRIORITIES - 1)  // Priority สูง
#define TASK_SENSOR_HUB_DAQ_STACK_SIZE  (2048u)  // Stack size เป็น words

// ฟังก์ชัน Task (infinite loop)
static void sensor_hub_daq_task(void *pvParameters)
{
    // --- One-time initialization ---
    // Initialize I2C, sensor, etc.

    // --- Infinite loop ---
    for (;;)
    {
        // ทำงานที่ต้องการ
        mtb_bmi270_read(&bmi270, &bmi270_data);

        // รอจนถึงรอบถัดไป (non-blocking delay)
        vTaskDelayUntil(&xLastWakeTime, xDelay);
    }
}

// สร้าง Task
BaseType_t status = xTaskCreate(
    sensor_hub_daq_task,              // ฟังก์ชัน Task
    "Sensor Hub DAQ",                 // ชื่อ (สำหรับ debug)
    TASK_SENSOR_HUB_DAQ_STACK_SIZE,   // ขนาด Stack
    NULL,                             // Parameter ส่งเข้า Task
    TASK_SENSOR_HUB_DAQ_PRIORITY,     // Priority
    NULL                              // Task handle (optional)
);
```

### 5.3 การหน่วงเวลาใน RTOS

```c
// ❌ แบบไม่ดี - blocking delay
vTaskDelay(100 / portTICK_PERIOD_MS);

// ✅ แบบดี - periodic delay (แม่นยำกว่า)
TickType_t xLastWakeTime = xTaskGetTickCount();
const TickType_t xDelay = 100 / portTICK_PERIOD_MS;  // 100ms

for (;;) {
    // ทำงาน...

    vTaskDelayUntil(&xLastWakeTime, xDelay);  // รอจนครบ 100ms จากรอบก่อน
}
```

**ความแตกต่าง:**
- `vTaskDelay()` - delay จากจุดที่เรียก
- `vTaskDelayUntil()` - delay จนถึงเวลาที่กำหนด (compensate เวลาทำงาน)

### 5.4 FreeRTOS Configuration

จาก `FreeRTOSConfig.h`:

```c
#define configUSE_PREEMPTION            1       // Preemptive scheduling
#define configTICK_RATE_HZ              1000    // 1ms per tick
#define configMAX_PRIORITIES            7       // 7 ระดับ priority
#define configMINIMAL_STACK_SIZE        256     // Stack ขั้นต่ำ (words)
#define configTOTAL_HEAP_SIZE           (50*1024)  // 50KB heap
#define configUSE_TICKLESS_IDLE         2       // ประหยัดพลังงาน
#define configENABLE_FPU                1       // ใช้ Floating Point Unit
```

---

## 6. การทำงานกับเซนเซอร์

### 6.1 BMI270 6-Axis IMU

เซนเซอร์ประกอบด้วย:
- **Accelerometer:** วัดความเร่ง 3 แกน (X, Y, Z) หน่วย m/s²
- **Gyroscope:** วัดความเร็วเชิงมุม 3 แกน หน่วย rad/s หรือ °/s

### 6.2 การ Initialize เซนเซอร์

```c
static mtb_bmi270_t bmi270;
static mtb_bmi270_data_t bmi270_data;

// 1. Initialize เซนเซอร์ผ่าน I2C
result = mtb_bmi270_init_i2c(&bmi270,
                             &CYBSP_I2C_CONTROLLER_hal_obj,
                             MTB_BMI270_ADDRESS_DEFAULT);

// 2. ตั้งค่า default configuration
result = mtb_bmi270_config_default(&bmi270);
```

### 6.3 การอ่านค่าและแปลงหน่วย

ค่าดิบจากเซนเซอร์เป็น **LSB (Least Significant Bit)** ต้องแปลงเป็นหน่วยจริง:

```c
// อ่านค่าจากเซนเซอร์
result = mtb_bmi270_read(&bmi270, &bmi270_data);

// ค่าดิบ: bmi270_data.sensor_data.acc.x (int16_t)
// แปลงเป็น m/s²
float accel_x = lsb_to_mps2(bmi270_data.sensor_data.acc.x,
                            ACC_RANGE_2G,
                            bmi270.sensor.resolution);
```

**สูตรแปลงหน่วย Accelerometer (LSB → m/s²):**

```c
#define GRAVITY_EARTH (9.80665f)
#define ACC_RANGE_2G  (2.0f)

static float lsb_to_mps2(int16_t val, int8_t g_range, uint8_t bit_width)
{
    // half_scale = 2^(bit_width-1) = 32768 สำหรับ 16-bit
    float half_scale = (float)(1u << (bit_width - 1u));

    // สูตร: (g * val * range) / half_scale
    return ((GRAVITY_EARTH) * val * g_range) / half_scale;
}
```

**สูตรแปลงหน่วย Gyroscope (LSB → rad/s):**

```c
#define DEG_TO_RAD    (0.01745f)  // π/180
#define GYR_RANGE_DPS (2000.0f)   // ±2000 degrees per second

static float lsb_to_rps(int16_t val, float dps, uint8_t bit_width)
{
    float half_scale = (float)(1u << (bit_width - 1u));

    // แปลง degree/s เป็น rad/s
    return ((DEG_TO_RAD) * ((dps) / (half_scale)) * (val));
}
```

### 6.4 การตรวจจับ Orientation

วิเคราะห์ว่าแกนไหนมีค่า acceleration มากที่สุด = แกนนั้นชี้ตามแรงโน้มถ่วง

```c
static cy_rslt_t motion_sensor_update_orientation(void)
{
    int16_t abs_x = abs(bmi270_data.sensor_data.acc.x);
    int16_t abs_y = abs(bmi270_data.sensor_data.acc.y);
    int16_t abs_z = abs(bmi270_data.sensor_data.acc.z);

    // แกน Z มีค่ามากที่สุด = บอร์ดวางราบ
    if ((abs_z > abs_x) && (abs_z > abs_y))
    {
        if (bmi270_data.sensor_data.acc.z < 0)
            printf("Orientation = ORIENTATION_DOWN\r\n");   // คว่ำหน้าลง
        else
            printf("Orientation = ORIENTATION_UP\r\n");     // หงายหน้าขึ้น
    }
    // แกน Y มีค่ามากที่สุด
    else if ((abs_y > abs_x) && (abs_y > abs_z))
    {
        // TOP_EDGE หรือ BOTTOM_EDGE
    }
    // แกน X มีค่ามากที่สุด
    else
    {
        // LEFT_EDGE หรือ RIGHT_EDGE
    }

    return CY_RSLT_SUCCESS;
}
```

---

## 7. รูปแบบการเขียนโค้ดที่ดี

### 7.1 Error Handling

ตรวจสอบผลลัพธ์ทุกครั้งที่เรียกฟังก์ชัน:

```c
// ✅ ถูกต้อง - ตรวจสอบ error
result = cybsp_init();
if(CY_RSLT_SUCCESS != result) {
    handle_app_error();
}

// ❌ ผิด - ไม่ตรวจสอบ
cybsp_init();  // อาจ fail แต่ไม่รู้
```

### 7.2 Error Handler Function

```c
__STATIC_INLINE void handle_app_error(void)
{
    __disable_irq();  // ปิด interrupt ทั้งหมด
    CY_ASSERT(0);     // Trigger debugger (ถ้าต่ออยู่)
    while(true);      // หยุดทำงาน (รอ watchdog reset)
}
```

### 7.3 Header Guard

ป้องกันการ include ซ้ำ:

```c
#ifndef _SENSOR_HUB_DAQ_TASK_H_
#define _SENSOR_HUB_DAQ_TASK_H_

#if defined(__cplusplus)
extern "C" {
#endif

// ... เนื้อหา header ...

#if defined(__cplusplus)
}
#endif

#endif /* _SENSOR_HUB_DAQ_TASK_H_ */
```

### 7.4 การใช้ `static` และ `volatile`

```c
// static - ซ่อนจาก file อื่น (internal linkage)
static mtb_hal_i2c_t i2c_obj;

// volatile - บอก compiler ว่าค่าอาจเปลี่ยนโดย hardware/ISR
volatile uint32_t interrupt_flag = 0;

// static ใน function - เก็บค่าข้าม function call
void counter(void) {
    static uint32_t count = 0;  // ไม่ reset ทุกครั้งที่เรียก
    count++;
}
```

### 7.5 Comment และ Documentation

```c
/*******************************************************************************
 * Function Name: lsb_to_mps2
 *******************************************************************************
 * Summary:
 *   This function converts the raw sensor value to meter/sec^2.
 *
 * Parameters:
 *   val       - raw value
 *   g_range   - The accelerometer range in multiples of g
 *   bit_width - data width in bits
 *
 * Return:
 *   float - acceleration in m/s²
 *
 ******************************************************************************/
static float lsb_to_mps2(int16_t val, int8_t g_range, uint8_t bit_width)
{
    // ...
}
```

---

## 8. Checklist เตรียมความพร้อมก่อนลงแล็บ

### พื้นฐาน C Programming
- [ ] เข้าใจ `int8_t`, `uint16_t`, `int32_t` และทำไมต้องใช้
- [ ] ใช้ pointer และ structure ได้
- [ ] เข้าใจ `#define`, `#ifdef`, `#ifndef`
- [ ] เข้าใจ bit operations: `<<`, `>>`, `&`, `|`, `^`, `~`

### Embedded C Concepts
- [ ] เข้าใจลำดับการ initialize ระบบ
- [ ] เข้าใจหลักการ HAL (Hardware Abstraction Layer)
- [ ] รู้จัก GPIO: Input/Output, Pull-up/Pull-down
- [ ] รู้จัก I2C: Master/Slave, Address, SCL/SDA
- [ ] รู้จัก UART: Baud rate, TX/RX
- [ ] เข้าใจ Interrupt และ ISR

### RTOS Concepts
- [ ] เข้าใจ Task และ Task Priority
- [ ] เข้าใจ Stack และ Heap
- [ ] ใช้ `vTaskDelay()` และ `vTaskDelayUntil()` ได้
- [ ] เข้าใจ Preemptive Scheduling

### Sensor Integration
- [ ] เข้าใจการอ่านค่าดิบ (raw value) จากเซนเซอร์
- [ ] สามารถแปลงค่า LSB เป็นหน่วยจริงได้
- [ ] เข้าใจ Range และ Resolution ของเซนเซอร์

### Best Practices
- [ ] ตรวจสอบ error หลังเรียกฟังก์ชัน
- [ ] ใช้ `static` และ `volatile` อย่างเหมาะสม
- [ ] เขียน comment อธิบายโค้ด
- [ ] ใช้ Header Guard ใน .h files

---

## แหล่งเรียนรู้เพิ่มเติม

1. **FreeRTOS Documentation:** https://www.freertos.org/Documentation/RTOS_book.html
2. **BMI270 Datasheet:** https://www.bosch-sensortec.com/products/motion-sensors/imus/bmi270/
3. **Infineon PSoC Edge Documentation:** https://www.infineon.com/cms/en/product/microcontroller/32-bit-psoc-arm-cortex-microcontroller/psoc-edge/
4. **ARM Cortex-M33 Technical Reference:** ARM Developer Documentation

---

> **หมายเหตุ:** เอกสารนี้จัดทำขึ้นจากการวิเคราะห์โปรเจค PSoC Edge Sensor Hub IMU เพื่อใช้ประกอบการเรียนการสอนวิชา Embedded C for IoT

**จัดทำโดย:** ระบบ AI Assistant
**วันที่:** มกราคม 2026

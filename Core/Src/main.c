/*==========================================================
 *
 *  STM32F401 QUADCOPTER FLIGHT CONTROLLER
 *
 *  IMU         : MPU6050
 *  Magnetometer: QMC5883L
 *  Receiver    : FlySky iA6B (PWM)
 *  ESC Output  : TIM2 PWM
 *  USB         : Telemetry
 *
 *==========================================================*/

#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/*==========================================================
                    HARDWARE HANDLES
==========================================================*/

I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim2;    // ESC PWM outputs
TIM_HandleTypeDef htim3;    // Receiver input capture


/************************************************************
                    SENSOR ADDRESSES
************************************************************/

#define MPU6050_ADDR      (0x68 << 1)
#define QMC5883_ADDR      (0x0D << 1) //not used for now

#define ACCEL_CONFIG_REG  0x1C
#define GYRO_CONFIG_REG   0x1B

/************************************************************
                    MOTOR LIMITS
************************************************************/

#define MOTOR_MIN         1000
#define MOTOR_IDLE        1070
#define MOTOR_MAX         2000

/************************************************************
                      PID LIMITS
************************************************************/

#define ITERM_LIMIT    100.0f

/************************************************************
                    RECEIVER LIMITS
************************************************************/

#define RC_MIN            1000
#define RC_CENTER         1500
#define RC_MAX            2000

#define RC_DEADBAND       20
#define THROTTLE_CUTOFF   1050

/************************************************************
                    MAXIMUM ANGLES
************************************************************/

#define MAX_ROLL_ANGLE    30.0f
#define MAX_PITCH_ANGLE   30.0f

/************************************************************
                    FILTER CONSTANTS
************************************************************/

#define COMPLEMENTARY_ALPHA   0.98f

/************************************************************
                    LOOP TIME
************************************************************/

#define CONTROL_DT       0.01f     // 100 Hz

/************************************************************
                    ARMING STATES
************************************************************/

#define DISARMED         0
#define ARMED            1

/************************************************************
                    ACCEL CALIBRATION
Values below are from your external calibration tool,
computed in m/s^2. Dividing by 9.80665f here converts
them to g at compile time (constant folding — this
costs nothing at runtime, the division never happens
in the flight loop).
************************************************************/

#define ACCEL_X_SCALE   0.993381f
#define ACCEL_X_BIAS_G  (-0.392994f / 9.80665f)

#define ACCEL_Y_SCALE   0.969019f
#define ACCEL_Y_BIAS_G  (0.023087f / 9.80665f)

#define ACCEL_Z_SCALE   1.006776f
#define ACCEL_Z_BIAS_G  (-0.266798f / 9.80665f)

/************************************************************
                    GYRO CALIBRATION
Values below are from your external calibration tool,
computed in rad/s. Converting to deg/s here at compile
time so the gyro read function stays in DPS throughout,
matching your PID/attitude code.
************************************************************/

#define GYRO_X_SCALE    1.012799f
#define GYRO_X_BIAS_DPS (-0.000097f * 57.29578f)

#define GYRO_Y_SCALE    1.038174f
#define GYRO_Y_BIAS_DPS (-0.004874f * 57.29578f)

#define GYRO_Z_SCALE    1.015109f
#define GYRO_Z_BIAS_DPS (0.001763f * 57.29578f)

/************************************************************
                    RAW SENSOR DATA
************************************************************/

int16_t Accel_X_RAW;
int16_t Accel_Y_RAW;
int16_t Accel_Z_RAW;

int16_t Gyro_X_RAW;
int16_t Gyro_Y_RAW;
int16_t Gyro_Z_RAW;

int16_t Mag_X_RAW; //not used
int16_t Mag_Y_RAW; //not used

/************************************************************
                    SENSOR VALUES
************************************************************/

float Ax;
float Ay;
float Az;

float Gx;
float Gy;
float Gz;

float mx; //not used
float my; //not used

/************************************************************
                    ATTITUDE
************************************************************/

float Roll  = 0.0f;
float Pitch = 0.0f;
float Yaw   = 0.0f;

float RollAcc = 0.0f;
float PitchAcc = 0.0f;

/************************************************************
                    ATTITUDE SETPOINTS
************************************************************/

float DesiredRoll     = 0.0f;
float DesiredPitch    = 0.0f;
float DesiredYawRate  = 0.0f;

/************************************************************
                    PID GAINS
************************************************************/

float Roll_Kp = 1.3f;
float Roll_Ki = 0.03f;
float Roll_Kd = 0.25;

float Pitch_Kp = 1.3f;
float Pitch_Ki = 0.03f;
float Pitch_Kd = 0.25f;

float Yaw_Kp = 2.0f;
float Yaw_Ki = 0.02f;
float Yaw_Kd = 0.0f;

/************************************************************
                    PID VARIABLES
************************************************************/

float RollIntegral  = 0.0f;
float PitchIntegral = 0.0f;
float YawIntegral   = 0.0f;

float PrevRollError  = 0.0f;
float PrevPitchError = 0.0f;
float PrevYawError   = 0.0f;

/************************************************************
                    PID INTPUTS
************************************************************/

// Filtered RC values
float CH1_Filtered = 1500.0f;
float CH2_Filtered = 1500.0f;
float CH3_Filtered = 1000.0f;
float CH4_Filtered = 1500.0f;

// RC low-pass filter
#define RC_FILTER_ALPHA 0.15f

/************************************************************
                    PID OUTPUTS
************************************************************/

float RollPID;
float PitchPID;
float YawPID;

/************************************************************
                    MOTOR OUTPUTS
************************************************************/

uint16_t Motor1 = MOTOR_MIN;
uint16_t Motor2 = MOTOR_MIN;
uint16_t Motor3 = MOTOR_MIN;
uint16_t Motor4 = MOTOR_MIN;

/************************************************************
                    FLIGHT STATUS
************************************************************/

uint8_t Armed = DISARMED;

/************************************************************
                    TIME VARIABLES
************************************************************/

uint32_t prevTime = 0;
uint32_t lastLoop = 0;
float LoopDT = 0.01f;

/************************************************************
                    RECEIVER VARIABLES
************************************************************/

volatile uint32_t ch1_rise = 0;
volatile uint32_t ch2_rise = 0;
volatile uint32_t ch3_rise = 0;
volatile uint32_t ch4_rise = 0;

volatile uint16_t CH1 = 1500;     // Roll
volatile uint16_t CH2 = 1500;     // Pitch
volatile uint16_t CH3 = 1000;     // Throttle
volatile uint16_t CH4 = 1500;     // Yaw

/************************************************************
                    FUNCTION PROTOTYPES
************************************************************/

/* Clock */
void SystemClock_Config(void);

/* Peripheral Initialization */
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);

/************************************************************
                    MPU6050 FUNCTIONS
************************************************************/

void MPU6050_Init(void);
void MPU6050_Read_Accel(void);
void MPU6050_Read_Gyro(void);

/************************************************************
                    QMC5883L FUNCTIONS
************************************************************/

void QMC5883L_Init(void);
void QMC5883L_Read_Yaw(void);

/************************************************************
                    ATTITUDE ESTIMATION
************************************************************/

void Calculate_Attitude(void);

/************************************************************
                    MOTOR FUNCTIONS
************************************************************/

void Motor_Set_us(uint8_t motor, uint16_t us);
void Motor_Stop_All(void);
void Motor_Idle(void);
uint16_t Limit_Motor(uint16_t value);
void Safety_Check(void);

/************************************************************
                    PID FUNCTIONS
************************************************************/

void Filter_RC(void);
float Roll_PID(void);
float Pitch_PID(void);
float Yaw_PID(void);
void Reset_PID(void);

/************************************************************
                    RECEIVER FUNCTIONS
************************************************************/

void Print_RC(void);
void RC_To_Setpoint(void);

/************************************************************
                    FLIGHT CONTROL
************************************************************/

void Check_Arming(void);
void Flight_Control(void);

/************************************************************
                    TELEMETRY
************************************************************/

void Send_Telemetry(void);
void Print_PID_Debug(void);

/*==========================================================
                    MPU6050 FUNCTIONS
==========================================================*/

/*
    Initializes MPU6050.

    - Wakes the sensor.
    - Sets sample rate.
    - Configures accelerometer to ±2g.
    - Configures gyroscope to ±250 dps.
    - Enables I2C bypass mode so the QMC5883L can
      communicate directly on the I2C bus.
*/

void MPU6050_Init(void)
{
    uint8_t check;
    uint8_t data;

    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x75, 1, &check, 1, 1000);

    if(check == 0x68)
    {
        /* Wake sensor */
        data = 0x00;
        HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x6B, 1, &data, 1, 1000);

        /* Sample Rate = 1kHz / (7 + 1) = 125 Hz */
        data = 0x07;
        HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x19, 1, &data, 1, 1000);

        /* Accelerometer ±2g */
        data = 0x00;
        HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, ACCEL_CONFIG_REG, 1, &data, 1, 1000);

        /* Gyroscope ±250 deg/sec */
        data = 0x00;
        HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, GYRO_CONFIG_REG, 1, &data, 1, 1000);

        /* Enable bypass mode for magnetometer */
        data = 0x02;
        HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x37, 1, &data, 1, 1000);
    }
}

/*
    Reads accelerometer data and applies calibration.

    Output units: g
*/
void MPU6050_Read_Accel(void)
{
    uint8_t data[6];

    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B, 1, data, 6, 1000);

    Accel_X_RAW = (int16_t)(data[0] << 8 | data[1]);
    Accel_Y_RAW = (int16_t)(data[2] << 8 | data[3]);
    Accel_Z_RAW = (int16_t)(data[4] << 8 | data[5]);

    /* Step 1: raw register counts -> uncalibrated g, using
       the datasheet sensitivity for +/-2g range (16384 LSB/g) */
    float Ax_raw_g = (float)Accel_X_RAW / 16384.0f;
    float Ay_raw_g = (float)Accel_Y_RAW / 16384.0f;
    float Az_raw_g = (float)Accel_Z_RAW / 16384.0f;

    /* Step 2: apply per-axis scale + bias calibration directly in g units*/
    Ax = (Ax_raw_g * ACCEL_X_SCALE) + ACCEL_X_BIAS_G;
    Ay = (Ay_raw_g * ACCEL_Y_SCALE) + ACCEL_Y_BIAS_G;
    Az = (Az_raw_g * ACCEL_Z_SCALE) + ACCEL_Z_BIAS_G;
}

/*
    Reads gyroscope data and applies calibration.

    Output units: degrees/sec
*/
void MPU6050_Read_Gyro(void)
{
    uint8_t data[6];

    HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x43, 1, data, 6, 1000);

    Gyro_X_RAW = (int16_t)(data[0] << 8 | data[1]);
    Gyro_Y_RAW = (int16_t)(data[2] << 8 | data[3]);
    Gyro_Z_RAW = (int16_t)(data[4] << 8 | data[5]);

    /* Step 1: raw register counts -> uncalibrated deg/s, using
       the datasheet sensitivity for +/-250 dps range (131 LSB/dps) */
    float Gx_raw_dps = (float)Gyro_X_RAW / 131.0f;
    float Gy_raw_dps = (float)Gyro_Y_RAW / 131.0f;
    float Gz_raw_dps = (float)Gyro_Z_RAW / 131.0f;

    /* Step 2: apply per-axis scale + bias calibration directly in deg/s*/
    Gx = (Gx_raw_dps * GYRO_X_SCALE) + GYRO_X_BIAS_DPS;
    Gy = (Gy_raw_dps * GYRO_Y_SCALE) + GYRO_Y_BIAS_DPS;
    Gz = (Gz_raw_dps * GYRO_Z_SCALE) + GYRO_Z_BIAS_DPS;
}

/*==========================================================
                    QMC5883L FUNCTIONS
==========================================================*/

/*
    Continuous mode.
    200 Hz output rate.
    8G range.
    512 oversampling.
*/

void QMC5883L_Init(void)
{
    uint8_t config = 0x1D;

    HAL_I2C_Mem_Write(&hi2c1, QMC5883_ADDR, 0x09, 1, &config, 1, 1000);
}

/*
    Reads heading angle.

    Hard iron offsets should be determined
    experimentally after calibration.
*/

void QMC5883L_Read_Yaw(void)
{
    uint8_t data[6];

    HAL_I2C_Mem_Read(&hi2c1, QMC5883_ADDR, 0x00, 1,  data, 6, 1000);

    Mag_X_RAW = (int16_t)(data[1] << 8 | data[0]);
    Mag_Y_RAW = (int16_t)(data[3] << 8 | data[2]);

    /* Hard iron calibration */

    mx = Mag_X_RAW - 2775.0f;
    my = Mag_Y_RAW - 2250.0f;

    Yaw = atan2f(my, mx) * 57.2958f;

    if(Yaw < 0)
        Yaw += 360.0f;

    Yaw -= 320.0f; //yaw heading offset

    if(Yaw < 0)
        Yaw += 360.0f;

    if(Yaw >= 360)
        Yaw -= 360.0f;
}

/*==========================================================
                ATTITUDE ESTIMATION
==========================================================*/

/*
    Calculates roll and pitch using:

    Accelerometer:
        Long-term stability.

    Gyroscope:
        Fast response.

    Complementary filter:
        Combines both.

    Yaw:
        Obtained from QMC5883L.
*/

void Calculate_Attitude(void)
{
    MPU6050_Read_Accel();
    MPU6050_Read_Gyro();
    QMC5883L_Read_Yaw();

    uint32_t currentTime = HAL_GetTick();
    float dt = (currentTime - prevTime) / 1000.0f;
    prevTime = currentTime;
    LoopDT = dt;

    if(dt <= 0.0f || dt > 0.1f)
        dt = CONTROL_DT;

    /*----------------------------------------------------
      MPU orientation

            +Y (Front)
               ^
               |
               |
     -X <------O------> +X (Right)
               |
               |
             Rear

      Roll  = rotation about X
      Pitch = rotation about Y
    ----------------------------------------------------*/

    RollAcc = atan2f(-Ax,
                     sqrtf(Ay*Ay + Az*Az))
                     *57.29578f;

    PitchAcc = atan2f(Ay,
                      sqrtf(Ax*Ax + Az*Az))
                      *57.29578f;

    Roll = COMPLEMENTARY_ALPHA *
           (Roll + Gx * dt) +
           (1.0f - COMPLEMENTARY_ALPHA) * RollAcc;

    Pitch = COMPLEMENTARY_ALPHA *
            (Pitch + Gy * dt) +
            (1.0f - COMPLEMENTARY_ALPHA) * PitchAcc;
}
/*==========================================================
                    DEADBAND
==========================================================*/

int ApplyDeadband(int value)
{
    if(value > -RC_DEADBAND && value < RC_DEADBAND)
    {
        return 0;
    }

    return value;
}

/*==========================================================
                RC SETPOINT GENERATION
==========================================================*/

void RC_To_Setpoint(void)
{
	int rollInput  = (int)(CH1_Filtered - RC_CENTER);
	int pitchInput = (int)(CH2_Filtered - RC_CENTER);
	int yawInput   = (int)(CH4_Filtered - RC_CENTER);

    rollInput  = ApplyDeadband(rollInput);
    pitchInput = ApplyDeadband(pitchInput);
    yawInput   = ApplyDeadband(yawInput);

    /*
        Convert stick position
        into desired angle.
    */

    DesiredRoll = ((float)rollInput / 500.0f) * MAX_ROLL_ANGLE;

    DesiredPitch = ((float)pitchInput / 500.0f) * MAX_PITCH_ANGLE;

    /*
        Yaw is normally controlled
        as rotational rate.
    */

    DesiredYawRate =
        ((float)yawInput / 500.0f)
        * 100.0f;
}

/*==========================================================
                    ARMING
==========================================================*/

void Check_Arming(void)
{
	if(CH3 < THROTTLE_CUTOFF)
	    Armed = DISARMED;

	if(CH3 > 1100)
	    Armed = ARMED;
}

/*==========================================================
                    INPUT Filter
==========================================================*/

void Filter_RC(void)
{
    CH1_Filtered += RC_FILTER_ALPHA * ((float)CH1 - CH1_Filtered);
    CH2_Filtered += RC_FILTER_ALPHA * ((float)CH2 - CH2_Filtered);
    CH3_Filtered += RC_FILTER_ALPHA * ((float)CH3 - CH3_Filtered);
    CH4_Filtered += RC_FILTER_ALPHA * ((float)CH4 - CH4_Filtered);
}

/*==========================================================
                    TELEMETRY
==========================================================*/

void Send_Telemetry(void)
{
    char msg[128];

    //Convert to same units as Phyphox (converting G to ms^-2 and degrees/sec to rad/sec)

    float ax = Ax * 9.80665f;
    float ay = Ay * 9.80665f;
    float az = Az * 9.80665f;

    float gx = Gx * 0.017453293f;
    float gy = Gy * 0.017453293f;
    float gz = Gz * 0.017453293f;

    sprintf(msg, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\r\n", ax, ay, az, gx, gy, gz);

    CDC_Transmit_FS((uint8_t *)msg, strlen(msg));
}

/*==========================================================
                    MOTOR FUNCTIONS
==========================================================*/

/*
    Motor numbering:

             Front

        A3(cw)        A2(ccw)


        A0(ccw)       A1(cw)

             Rear
*/

/*
    Constrains ESC pulse width.
*/

uint16_t Limit_Motor(uint16_t value)
{
    if(value < MOTOR_MIN)
        value = MOTOR_MIN;

    if(value > MOTOR_MAX)
        value = MOTOR_MAX;

    return value;
}

void Motor_Set_us(uint8_t motor, uint16_t us)
{
    us = Limit_Motor(us);

    switch(motor)
    {
        case 1:
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, us);
            break;

        case 2:
            __HAL_TIM_SET_COMPARE( &htim2, TIM_CHANNEL_2, us);
            break;

        case 3:
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, us);
            break;

        case 4:
            __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, us);
            break;
    }
}

void Motor_Stop_All(void)
{
    Motor1 = MOTOR_MIN;
    Motor2 = MOTOR_MIN;
    Motor3 = MOTOR_MIN;
    Motor4 = MOTOR_MIN;

    Motor_Set_us(1, Motor1);
    Motor_Set_us(2, Motor2);
    Motor_Set_us(3, Motor3);
    Motor_Set_us(4, Motor4);
}

/*==========================================================
                    PID FUNCTIONS
==========================================================*/

float Roll_PID(void)
{
    float error = DesiredRoll - Roll;

    RollIntegral += error * LoopDT;

    if(RollIntegral > ITERM_LIMIT)
        RollIntegral = ITERM_LIMIT;

    if(RollIntegral < -ITERM_LIMIT)
        RollIntegral = -ITERM_LIMIT;

    PrevRollError = error;

    return
        Roll_Kp * error +
        Roll_Ki * RollIntegral -
        Roll_Kd * Gx;
}

float Pitch_PID(void)
{
    float error = DesiredPitch - Pitch;

    PitchIntegral += error * LoopDT;

    if(PitchIntegral > ITERM_LIMIT)
        PitchIntegral = ITERM_LIMIT;

    if(PitchIntegral < -ITERM_LIMIT)
        PitchIntegral = -ITERM_LIMIT;

    PrevPitchError = error;

    return
        Pitch_Kp * error +
        Pitch_Ki * PitchIntegral -
        Pitch_Kd * Gy;
}

float Yaw_PID(void)
{
    float error = DesiredYawRate - Gz;

    YawIntegral += error * LoopDT;

    if(YawIntegral > ITERM_LIMIT)
        YawIntegral = ITERM_LIMIT;

    if(YawIntegral < -ITERM_LIMIT)
        YawIntegral = -ITERM_LIMIT;

    float derivative = (error - PrevYawError) / LoopDT;

    PrevYawError = error;

    return
        Yaw_Kp * error +
        Yaw_Ki * YawIntegral +
        Yaw_Kd * derivative;
}

void Reset_PID(void)
{
    RollIntegral = 0;
    PitchIntegral = 0;
    YawIntegral = 0;

    PrevRollError = 0;
    PrevPitchError = 0;
    PrevYawError = 0;
}

void Print_PID_Debug(void)
{
    static uint32_t lastPrint = 0;

    if(HAL_GetTick() - lastPrint < 100)
        return;

    lastPrint = HAL_GetTick();

    char msg[200];

    sprintf(msg,
        "A %.2f %.2f %.2f | "
        "G %.2f %.2f %.2f | "
        "R %.2f P %.2f | "
        "M %4d %4d %4d %4d\r\n",

        Ax, Ay, Az,
        Gx, Gy, Gz,
        Roll, Pitch,
        Motor1, Motor2, Motor3, Motor4
    );

    CDC_Transmit_FS((uint8_t*)msg, strlen(msg));
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1000;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim3, &sConfigIC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/*==========================================================
                    RECEIVER INPUT
==========================================================*/

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    uint32_t value;

    if(htim->Instance != TIM3)
        return;

    /* ---------------- CH1 ---------------- */

    if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
    {
        value = HAL_TIM_ReadCapturedValue(htim,
                                          TIM_CHANNEL_1);

        if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6))
        {
            ch1_rise = value;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                    htim,
                    TIM_CHANNEL_1,
                    TIM_INPUTCHANNELPOLARITY_FALLING);
        }
        else
        {
            if(value >= ch1_rise)
                CH1 = value - ch1_rise;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                    htim,
                    TIM_CHANNEL_1,
                    TIM_INPUTCHANNELPOLARITY_RISING);
        }
    }

    /* ---------------- CH2 ---------------- */

    if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2)
    {
        value = HAL_TIM_ReadCapturedValue(htim,
                                          TIM_CHANNEL_2);

        if(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_7))
        {
            ch2_rise = value;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                    htim,
                    TIM_CHANNEL_2,
                    TIM_INPUTCHANNELPOLARITY_FALLING);
        }
        else
        {
            if(value >= ch2_rise)
                CH2 = value - ch2_rise;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                    htim,
                    TIM_CHANNEL_2,
                    TIM_INPUTCHANNELPOLARITY_RISING);
        }
    }

    /* ---------------- CH3 ---------------- */

    if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_3)
    {
        value = HAL_TIM_ReadCapturedValue(htim,
                                          TIM_CHANNEL_3);

        if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0))
        {
            ch3_rise = value;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                    htim,
                    TIM_CHANNEL_3,
                    TIM_INPUTCHANNELPOLARITY_FALLING);
        }
        else
        {
            if(value >= ch3_rise)
                CH3 = value - ch3_rise;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                    htim,
                    TIM_CHANNEL_3,
                    TIM_INPUTCHANNELPOLARITY_RISING);
        }
    }

    /* ---------------- CH4 ---------------- */

    if(htim->Channel == HAL_TIM_ACTIVE_CHANNEL_4)
    {
        value = HAL_TIM_ReadCapturedValue(htim,
                                          TIM_CHANNEL_4);

        if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1))
        {
            ch4_rise = value;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                    htim,
                    TIM_CHANNEL_4,
                    TIM_INPUTCHANNELPOLARITY_FALLING);
        }
        else
        {
            if(value >= ch4_rise)
                CH4 = value - ch4_rise;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                    htim,
                    TIM_CHANNEL_4,
                    TIM_INPUTCHANNELPOLARITY_RISING);
        }
    }
}

void Print_RC(void)
{
    char msg[80];

    sprintf(msg,
            "CH1:%d CH2:%d CH3:%d CH4:%d\r\n",
            CH1,
            CH2,
            CH3,
            CH4);

    CDC_Transmit_FS(
            (uint8_t*)msg,
            strlen(msg));
}

/*==========================================================
                    FLIGHT CONTROL
==========================================================*/

void Flight_Control(void)
{
    int throttle;
    Filter_RC();
    RC_To_Setpoint();

    RollPID = Roll_PID();
    PitchPID = Pitch_PID();
    YawPID = 0;

    throttle = (int)CH3_Filtered;

    /*
        Keep motors spinning when armed.
    */

    if(throttle < MOTOR_IDLE)
        throttle = MOTOR_IDLE;

    /*
        X Quad Mixer
    */

    Motor1 = throttle - PitchPID + RollPID - YawPID;   // A0 rear left
    Motor2 = throttle - PitchPID - RollPID + YawPID;   // A1 rear right
    Motor3 = throttle + PitchPID - RollPID - YawPID;   // A2 front right
    Motor4 = throttle + PitchPID + RollPID + YawPID;   // A3 front left

    /*
        Limit outputs.
    */

//Just keeping for testing, will be deleting the following four lines in future if drone behaves normally
//    Motor1 = Limit_Motor(Motor1);
//    Motor2 = Limit_Motor(Motor2);
//    Motor3 = Limit_Motor(Motor3);
//    Motor4 = Limit_Motor(Motor4);

    Motor_Set_us(1, Motor1);
    Motor_Set_us(2, Motor2);
    Motor_Set_us(3, Motor3);
    Motor_Set_us(4, Motor4);
}

void Safety_Check(void)
{
    /*
        Extreme angles indicate crash.
    */

    if(fabs(Roll) > 60.0f ||
       fabs(Pitch) > 60.0f)
    {
        Armed = DISARMED;

        Motor_Stop_All();

        Reset_PID();
    }
}

/*==========================================================
                        MAIN
==========================================================*/

int main(void)
{
    /*--------------------------------------
                HAL Initialization
    --------------------------------------*/

    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_USB_DEVICE_Init();

    MX_TIM2_Init();
    MX_TIM3_Init();

    HAL_Delay(1000);

    /*--------------------------------------
            Receiver Capture Start
    --------------------------------------*/

    HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);
    HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_2);
    HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_3);
    HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_4);

    /*--------------------------------------
                ESC PWM Start
    --------------------------------------*/

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);

    /*--------------------------------------
            Put motors at minimum
    --------------------------------------*/

    Motor_Stop_All();
    HAL_Delay(3000);

    /*--------------------------------------
                Sensor Initialization
    --------------------------------------*/

    MPU6050_Init();
//    QMC5883L_Init();

    HAL_Delay(200);

    Calculate_Attitude();
    Roll = RollAcc;
    Pitch = PitchAcc;
    /*--------------------------------------
                Timer Initialization
    --------------------------------------*/

    prevTime = HAL_GetTick();
    lastLoop = HAL_GetTick();

    /*--------------------------------------
                ESC Arming Delay
    --------------------------------------*/

    HAL_Delay(3000);

    /*======================================================
                        MAIN LOOP
    ======================================================*/

    while(1)
    {

        /*----------------------------------
                Control Loop

               10 ms = 100 Hz
        ----------------------------------*/

    	if(HAL_GetTick() - lastLoop >= 10)
    	{
    	    lastLoop += 10;

			/*----------------------------------
				Read sensors and estimate angle
			----------------------------------*/

			Calculate_Attitude();

			/*----------------------------------
					Check arming
			----------------------------------*/

			Check_Arming();

			/*----------------------------------
					Safety check
			----------------------------------*/

			Safety_Check();

			/*----------------------------------
					Flight control
			----------------------------------*/

			if(Armed)
			{
				Flight_Control();
			}
			else
			{
				Motor_Stop_All();

				Reset_PID();
			}

			/*----------------------------------
					Telemetry
			----------------------------------*/

//			  Print_PID_Debug();

        }
    }
}

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

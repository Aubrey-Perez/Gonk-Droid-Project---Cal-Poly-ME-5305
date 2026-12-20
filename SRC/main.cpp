/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bmi270.h"
#include "urm37.h"
#include "servo.h"
#include "kinematics.h"
#include "gait.h"
#include "alpha_beta_filter.h"
#include "WADC.h"

#include <stdio.h>
#include <string.h>
#include <cmath>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
static constexpr float PI = 3.14159265359f;
static constexpr float DEG_TO_RAD = PI / 180.0f;

static constexpr float L1 = 67;
static constexpr float L2 = 67.5f;

// Replace with measured values after modification
static constexpr float HIP_OFFSET_Y = 0.0f;
static constexpr float HIP_OFFSET_Z = 54.5f;

Kinematics legIK(
    L1,
    L2,
    HIP_OFFSET_Y,
    HIP_OFFSET_Z
);

Gait gait;

// Desired ankle positions
FootPosition leftFoot{};
FootPosition rightFoot{};

// Calculated joint angles
JointAngles leftJoints{};
JointAngles rightJoints{};

// Controller timing
uint32_t lastIKUpdate = 0;
uint32_t lastUSENUpdate = 0;

float gaitTime = 0.0f;
// Use a half-length first step to enter the walking trajectory from stand.
bool gaitFirstStep = true;

bool pwmEnabled = false; //variable for pwm enable/disable through UART
uint8_t uartCommand = 0;

// Robot operating modes
enum class RobotMode
{
    Idle,
    Stand,
    CrouchTest,
    Walk,
    TurnLeft,
    TurnRight,
    Fault
};

RobotMode robotMode = RobotMode::Idle;

static constexpr float US_PER_RAD = 2000.0f / PI;

ServoCalibration servos[8] =
{
    // Timer, Channel, Zero pulse, Gain, Direction,
    // Min pulse, Max pulse, Min angle, Max angle

    // Left leg
    {&htim3, TIM_CHANNEL_1, 1520.0f, US_PER_RAD,
     1.0f, 500, 2500, -PI/2, PI/2},

    {&htim3, TIM_CHANNEL_2, 1350.0f, US_PER_RAD,
     1.0f, 500, 2500, -PI/2, PI/2},

    {&htim3, TIM_CHANNEL_3, 1520.0f, US_PER_RAD,
     1.0f, 500, 2500, -PI/2, PI/2},

    {&htim3, TIM_CHANNEL_4, 1500.0f, US_PER_RAD,
     1.0f, 500, 2500, -PI/2, PI/2},

    // Right leg
    {&htim1, TIM_CHANNEL_1, 1550.0f, US_PER_RAD,
     1.0f, 500, 2500, -PI/2, PI/2},

    {&htim1, TIM_CHANNEL_2, 1530.0f, US_PER_RAD,
     -1.0f, 500, 2500, -PI/2, PI/2},

    {&htim1, TIM_CHANNEL_3, 1450.0f, US_PER_RAD,
     -1.0f, 500, 2500, -PI/2, PI/2},

    {&htim1, TIM_CHANNEL_4, 1500.0f, US_PER_RAD,
     -1.0f, 500, 2500, -PI/2, PI/2}
};

static constexpr uint32_t USEN_POLL_PERIOD_MS = 100U;
static constexpr float USEN_MIN_CM = 2.0f;
static constexpr float USEN_MAX_CM = 800.0f;
static constexpr float FILTER_ALPHA = 0.05f;
static constexpr float FILTER_BETA = 0.005f;
static constexpr uint32_t FILTER_RESET_GAP_MS = 500U;

static URM37 ultrasonic(htim4, htim2,
                        USEN_COMP_TRIG_GPIO_Port, USEN_COMP_TRIG_Pin);
static AlphaBetaFilter usenFilter(FILTER_ALPHA, FILTER_BETA, FILTER_RESET_GAP_MS);

#define BMI270_ADDR (0x69 << 1)

struct bmi2_dev imu = {};
uint8_t imu_address = BMI270_ADDR;

char uartBuffer[150];

char message[100];
uint16_t pvalues[8];

static constexpr uint32_t conv_num = 0b0111;
static constexpr uint32_t tim_num = 0x7FFFFF8;




/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

//very useful Print Function
static void Print(const char *message)
{
    HAL_UART_Transmit(
        &huart3,
        (uint8_t *)message,
        (uint16_t)strlen(message),
        100
    );
}

//I2C for IMU read func
int8_t BMI270_Read(uint8_t reg, uint8_t *data, uint32_t len, void *intf_ptr)
{
	uint8_t addr = *(uint8_t *)intf_ptr;
	return HAL_I2C_Mem_Read(
	&hi2c1,
	addr,
	reg,
	I2C_MEMADD_SIZE_8BIT,
	data,
	len,
	100
	) == HAL_OK? 0 : -1;
}

//I2C for IMU write func
int8_t BMI270_Write(uint8_t reg, const uint8_t *data, uint32_t len, void *intf_ptr)
{
	uint8_t addr = *(uint8_t *)intf_ptr;
	return HAL_I2C_Mem_Write(
	&hi2c1,
	addr,
	reg,
	I2C_MEMADD_SIZE_8BIT,
	(uint8_t *)data,
	len,
	100
	) == HAL_OK? 0 : -1;
}

void BMI270_Delay(uint32_t period, void *intf_ptr)
{
	HAL_Delay((period+999)/1000);
}



//IMU init, from bosch api
int8_t BMI270_Init()
{
    imu.intf = BMI2_I2C_INTF;
    imu.intf_ptr = &imu_address;

    imu.read = BMI270_Read;
    imu.write = BMI270_Write;
    imu.delay_us = BMI270_Delay;

    imu.read_write_len = 32;
    imu.config_file_ptr = NULL;

    int8_t result = bmi270_init(&imu);

    if (result != BMI2_OK)
        return result;

    struct bmi2_sens_config config[2] = {};

    config[0].type = BMI2_ACCEL;
    config[1].type = BMI2_GYRO;

    result = bmi270_get_sensor_config(config, 2, &imu);

    if (result != BMI2_OK)
        return result;

    // Accelerometer configuration
    config[0].cfg.acc.odr = BMI2_ACC_ODR_100HZ;
    config[0].cfg.acc.range = BMI2_ACC_RANGE_2G;

    // Gyroscope configuration
    config[1].cfg.gyr.odr = BMI2_GYR_ODR_100HZ;
    config[1].cfg.gyr.range = BMI2_GYR_RANGE_250;

    result = bmi270_set_sensor_config(config, 2, &imu);

    if (result != BMI2_OK)
        return result;

    uint8_t sensors[2] = {BMI2_ACCEL, BMI2_GYRO};

    return bmi270_sensor_enable(sensors, 2, &imu);
}

//Poll USEN and apply filter
static bool PollUSEN(float &distanceCm)
{
    URM37::Measurement measurement{};
    const auto status = ultrasonic.read(measurement);
    if (status != URM37::Status::Ok)
    {
        Print("USEN error: ");
        Print(URM37::statusText(status));
        Print("\r\n");
        return false;
    }
    const float rawCm = static_cast<float>(measurement.pulseUs) / 50.0f;
    if (!std::isfinite(rawCm) || rawCm < USEN_MIN_CM || rawCm > USEN_MAX_CM)
    {
        Print("USEN invalid range\r\n");
        return false;
    }
    if (!usenFilter.update(rawCm, HAL_GetTick()))
    {
        Print("USEN filter update failed\r\n");
        return false;
    }
    distanceCm = usenFilter.distanceCm();
    return std::isfinite(distanceCm);
}

static bool PollIMU(float (&acceleration)[3])
{
    uint8_t data[6];
    const int8_t result = bmi2_get_regs(0x0C, data, 6, &imu);
    if (result != BMI2_OK)
    {
        snprintf(uartBuffer, sizeof(uartBuffer), "BMI270 read failed: %d\r\n", result);
        Print(uartBuffer);
        return false;
    }
    for (int i = 0; i < 3; ++i)
    {
        const int16_t raw = static_cast<int16_t>(data[2*i] | (data[2*i+1] << 8));
        acceleration[i] = raw * 9.80665f / 16384.0f;
    }
    return true;
}

//use IK calcs to set servos to wanted pulses
static bool ApplyJointAngles(
    const JointAngles& left,
    const JointAngles& right)
{
	float angles[8] =
	{
	    left.hipRoll,
	    left.hipPitch,
	    left.kneePitch,
	    left.anklePitch,

	    right.hipRoll,
	    right.hipPitch,
	    right.kneePitch,
	    right.anklePitch
	};

    // Validate all joint angles before moving
    // any of the servos.
    for (int i = 0; i < 8; i++)
    {
        if (!Servo_IsValid(servos[i], angles[i]))
        {
            return false;
        }
    }

    // Apply all eight joint angles
    for (int i = 0; i < 8; i++)
    {
        if (!Servo_WriteAngle(servos[i], angles[i]))
        {
            return false;
        }
    }

    return true;
}

//Start PWM for servos
static bool StartServos()
{
    // Preload calibrated neutral pulse widths
    for (int i = 0; i < 8; i++)
    {
        if (!Servo_WriteAngle(servos[i], 0.0f))
        {
            return false;
        }
    }

    // Start PWM generation
    for (int i = 0; i < 8; i++)
    {
        if (HAL_TIM_PWM_Start(
                servos[i].timer,
                servos[i].channel) != HAL_OK)
        {
            // Stop any channels already started
            for (int j = 0; j < i; j++)
            {
                HAL_TIM_PWM_Stop(
                    servos[j].timer,
                    servos[j].channel);
            }

            return false;
        }
    }

    return true;
}

//disable pwm (so Gronky doesn't tweak out during next run)
static void DisableServos()
{
    for (int i = 0; i < 8; i++)
    {
        HAL_TIM_PWM_Stop(
            servos[i].timer,
            servos[i].channel
        );
    }

    pwmEnabled = false;
    robotMode = RobotMode::Idle;
}

//updating robot state
static bool UpdateRobot(float dt)
{
    if (!std::isfinite(dt) || dt < 0.0f || !gait.isValid())
    {
        return false;
    }

    switch (robotMode)
    {
        case RobotMode::Idle:
            return true;

        case RobotMode::Stand:

            leftFoot =
                gait.getStandPosition(true);

            rightFoot =
                gait.getStandPosition(false);

            break;

        case RobotMode::CrouchTest:

            leftFoot =
                gait.getCrouchPosition(
                    gaitTime, true);

            rightFoot =
                gait.getCrouchPosition(
                    gaitTime, false);

            break;

        case RobotMode::Walk:

            leftFoot =
                gait.getFootPosition(
                    gaitTime, true, 0.0f, gaitFirstStep);

            rightFoot =
                gait.getFootPosition(
                    gaitTime, false, 0.0f, gaitFirstStep);

            break;

        case RobotMode::TurnLeft:

            leftFoot =
                gait.getTurnPosition(
                    gaitTime, true, 1.0f, gaitFirstStep);

            rightFoot =
                gait.getTurnPosition(
                    gaitTime, false, 1.0f, gaitFirstStep);

            break;

        case RobotMode::TurnRight:

            leftFoot =
                gait.getTurnPosition(
                    gaitTime, true, -1.0f, gaitFirstStep);

            rightFoot =
                gait.getTurnPosition(
                    gaitTime, false, -1.0f, gaitFirstStep);

            break;


        case RobotMode::Fault:
            return false;
    }

    // Solve 3D inverse kinematics
    bool leftValid =
        legIK.solve(
            leftFoot,
            leftJoints,
            true
        );

    bool rightValid =
        legIK.solve(
            rightFoot,
            rightJoints,
            false
        );

    if (!leftValid || !rightValid)
    {
        return false;
    }

    if (!ApplyJointAngles(
            leftJoints, rightJoints))
    {
        return false;
    }

    gaitTime += dt;

    // Clear before wrapping time so the entry step happens only once.
    if (gaitTime >= 0.5f * gait.period)
    {
        gaitFirstStep = false;
    }

    if (gaitTime >= gait.period)
    {
        gaitTime = fmodf(
            gaitTime, gait.period);
    }

    return true;
}


//robot state
static void ProcessCommand(uint8_t command)
{
    RobotMode requestedMode;

    switch (command)
    {
        case 'e':

            if (!pwmEnabled)
            {
                if (!StartServos())
                {
                    robotMode = RobotMode::Fault;
                    Print("PWM initialization failed\r\n");
                    return;
                }

                pwmEnabled = true;
                robotMode = RobotMode::Idle;

                Print("PWM enabled\r\n");
            }
            else
            {
                Print("PWM already enabled\r\n");
            }

            return;

        case 'p':

            DisableServos();
            Print("PWM disabled\r\n");
            return;

        case 'w':

            requestedMode = RobotMode::Walk;
            break;

        case 's':

            requestedMode = RobotMode::Stand;
            break;

        case 'c':

            requestedMode = RobotMode::CrouchTest;
            break;

        case 'l':

            requestedMode = RobotMode::TurnLeft;
            break;

        case 'r':

            requestedMode = RobotMode::TurnRight;
            break;

        case '\r':
        case '\n':
            return;

        default:

            Print("Invalid command\r\n");
            return;
    }

    // Require PWM to be enabled before commanding motion
    if (!pwmEnabled)
    {
        Print("PWM disabled. Send 'e' to enable\r\n");
        return;
    }

    // Reset trajectory time
    gaitTime = 0.0f;
    gaitFirstStep = true;
    lastIKUpdate = HAL_GetTick();

    // Change operating mode
    robotMode = requestedMode;

    switch (robotMode)
    {
        case RobotMode::Walk:
            Print("Walking\r\n");
            break;

        case RobotMode::Stand:
            Print("Standing\r\n");
            break;

        case RobotMode::CrouchTest:
            Print("Crouch test\r\n");
            break;

        default:
            break;
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */


  //initialize USEN
  const URM37::Status initStatus = ultrasonic.begin();

  if (initStatus != URM37::Status::Ok)
  {
      Print("URM37 initialization failed: ");
      Print(URM37::statusText(initStatus));
      Print("\r\n");

      HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
      Error_Handler();
  }






  //set gait parameters
  gait.stepLength = 40.0f;
  gait.stepHeight = 5.0f;
  gait.bodyHeight = 115.0f;

  gait.swayAmplitude = 40.0f;
  gait.supportRollDirection = 1.0f; // Lean toward support before lifting.
  gait.hipSpacing = 144.5f; // Upper hip-point spacing in the front-view sketch [mm].
  gait.transferHoldFraction = 0.20f;

  gait.hipOffsetY = HIP_OFFSET_Y;
  gait.hipOffsetZ = HIP_OFFSET_Z;

  gait.period = 3.0f;
  gait.dutyFactor = 0.75f;

  //ticks for task scheduling
  lastIKUpdate = HAL_GetTick();
  lastUSENUpdate = HAL_GetTick() - USEN_POLL_PERIOD_MS;

  Print("Robot initialization complete\r\n");

  //IMU init
    HAL_StatusTypeDef status;

    status = HAL_I2C_IsDeviceReady(
        &hi2c1,
        BMI270_ADDR,
        3,
        100
    );

    if (status == HAL_OK)
    {
        Print("BMI270 Detected\r\n");
    }
    else
    {
        Print("BMI270 Not Detected\r\n");
    }
    int8_t result = BMI270_Init();

    if (result == BMI2_OK)
    {
        sprintf(uartBuffer, "BMI270 Initialized\r\n");
    }
    else
    {
        sprintf(uartBuffer,
                "BMI270 Init Failed: %d\r\n", result);
    }

    Print(uartBuffer);

    if (result != BMI2_OK)
    {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);
        Error_Handler();
    }

    HAL_Delay(100);

    //ADC init
    ADC1->SQR1 = (ADC1->SQR1 & ~0xFU) | conv_num;
    ADC1->SMPR1 = (ADC1->SMPR1 & ~0x7FFFFFFU) | tim_num;

    WADC wadc1;
    wadc1.SPI_handle = &hspi2;
    wadc1.GPIO_CS = GPIOB;
    wadc1.CS_PIN = GPIO_PIN_12;

    HAL_ADC_Start(&hadc1);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET); // To set up ADS1235
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET); // To set up ADS1235
    wadc1.ConfigADC(0x87); // ADC measure AIN5 - AIN4
    wadc1.StartADC();


    // Task periods and retained sensor measurements.
    constexpr uint32_t IK_PERIOD_MS = 20U;
    constexpr uint32_t IMU_PERIOD_MS = 10U;
    constexpr uint32_t WADC_PERIOD_MS = 50U;
    constexpr uint32_t STAND_SETTLE_MS = 4000U;
    float distanceCm = 0.0f;
    float acceleration[3] = {};
    constexpr float alpha = 0.4f;
    constexpr float beta = 0.005f;
    float x_hat = 50.0f;
    float v_hat = 10.0f;
    uint32_t previous_time = HAL_GetTick();
    bool weightInitialized = false;
    bool run = true;

    uint8_t usenFailures = 0;
    constexpr uint8_t MAX_USEN_FAILURES = 5;

    // Enable PWM and command the standing pose before walking.
    pwmEnabled = StartServos();
    if (!pwmEnabled)
    {
        Print("PWM initialization failed\r\n");
        run = false;
    }
    else
    {
        robotMode = RobotMode::Stand;
        if (!UpdateRobot(0.0f))
        {
            Print("Initial stand IK fault\r\n");
            DisableServos();
            run = false;
        }
        else
        {
            HAL_Delay(STAND_SETTLE_MS);
        }
    }

    // Make every sensor task due on the first iteration.
    uint32_t now = HAL_GetTick();
    lastIKUpdate = now;
    lastUSENUpdate = now - USEN_POLL_PERIOD_MS;
    uint32_t lastIMUUpdate = now - IMU_PERIOD_MS;
    uint32_t lastWADCUpdate = now - WADC_PERIOD_MS;
    gaitTime = 0.0f;
    gaitFirstStep = true;
    if (run) robotMode = RobotMode::Walk;

  /* USER CODE END 2 */
  /* USER CODE BEGIN WHILE */
  while (run)
  {
      /* USER CODE END WHILE */
      /* USER CODE BEGIN 3 */
      if (HAL_UART_Receive(&huart3, &uartCommand, 1, 0) == HAL_OK)
          ProcessCommand(uartCommand);
      if (robotMode == RobotMode::Fault) break;

      now = HAL_GetTick();

      if (now - lastUSENUpdate >= USEN_POLL_PERIOD_MS)
      {
          lastUSENUpdate = now;

          if (PollUSEN(distanceCm))
          {
              usenFailures = 0;

              if (distanceCm < 20.0f)
              {
                  Print("Obstacle detected\r\n");
                  break;
              }
          }
          else
          {
              usenFailures++;

              if (usenFailures >= MAX_USEN_FAILURES)
              {
                  Print("USEN consecutive read failures\r\n");
                  break;
              }
          }
      }


      now = HAL_GetTick();
      if (now - lastIMUUpdate >= IMU_PERIOD_MS)
      {
          lastIMUUpdate = now;
          if (!PollIMU(acceleration)) break;
          if (std::fabs(acceleration[0]) < 3.0f &&
              (std::fabs(acceleration[1]) > 8.0f ||
               std::fabs(acceleration[2]) > 8.0f))
          {
              Print("Stop: fall detected\r\n");
              break;
          }
      }

      now = HAL_GetTick();
      if (now - lastWADCUpdate >= WADC_PERIOD_MS)
      {
          lastWADCUpdate = now;
          const int32_t wadc_read = wadc1.GetData();
          const uint32_t sampleTime = HAL_GetTick();
          const float dt = (sampleTime - previous_time) * 0.001f;
          previous_time = sampleTime;
          if (!weightInitialized)
          {
              x_hat = static_cast<float>(wadc_read);
              v_hat = 0.0f;
              weightInitialized = true;
          }
          else if (dt > 0.0f)
          {
              const float x_pred = x_hat + dt * v_hat;
              const float residual = static_cast<float>(wadc_read) - x_pred;
              x_hat = x_pred + alpha * residual;
              v_hat += (beta / dt) * residual;
              snprintf(message, sizeof(message), "WADC: %f\r\n", x_hat);
              Print(message);
          }
          if (!std::isfinite(x_hat) || !std::isfinite(v_hat))
          {
              Print("WADC filter fault\r\n");
              break;
          }
          if (x_hat > 100.0f)
          {
              Print("Stop: WADC threshold exceeded\r\n");
              break;
          }
      }

      now = HAL_GetTick();
      if (now - lastIKUpdate >= IK_PERIOD_MS)
      {
          const float dt = (now - lastIKUpdate) * 0.001f;
          lastIKUpdate = now;
          if (pwmEnabled && robotMode != RobotMode::Idle)
          {
              if (!UpdateRobot(dt))
              {
                  Print("IK fault\r\n");
                  DisableServos();
                  break;
              }
          }
      }
  }

  // Terminal stop sequence. Do not re-enable PWM if already disabled.
  robotMode = RobotMode::Stand;
  if (pwmEnabled)
  {
      if (UpdateRobot(0.0f)) HAL_Delay(STAND_SETTLE_MS);
      else Print("Shutdown stand IK fault\r\n");
  }
  DisableServos();
  robotMode = RobotMode::Stand;
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);

  // Keep main alive and acknowledge UART; reset required to re-arm.
  while (1)
  {
      if (HAL_UART_Receive(&huart3, &uartCommand, 1, 0) == HAL_OK)
      {
          if (uartCommand == 'p') Print("PWM disabled\r\n");
          else if (uartCommand != '\r' && uartCommand != '\n')
              Print("Stop latched; reset required to re-arm\r\n");
      }
  }

  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 24;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 8;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */

  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}


/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x20B17DB6;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}


/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 95;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 19999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 95;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 95;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 19999;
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
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 95;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, USR_LED1_Pin|USR_LED2_Pin|GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, WADC_CS_Pin|USEN_COMP_TRIG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : USR_LED1_Pin USR_LED2_Pin PC12 */
  GPIO_InitStruct.Pin = USR_LED1_Pin|USR_LED2_Pin|GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA4 PA5 PA6 */
  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : WADC_DRDY_Pin */
  GPIO_InitStruct.Pin = WADC_DRDY_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(WADC_DRDY_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : WADC_CS_Pin USEN_COMP_TRIG_Pin */
  GPIO_InitStruct.Pin = WADC_CS_Pin|USEN_COMP_TRIG_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_INT1_Pin */
  GPIO_InitStruct.Pin = IMU_INT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IMU_INT1_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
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

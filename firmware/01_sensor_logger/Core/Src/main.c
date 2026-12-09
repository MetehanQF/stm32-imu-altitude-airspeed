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
#include "usb_host.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
extern I2C_HandleTypeDef hi2c2;
extern UART_HandleTypeDef huart2;

extern UART_HandleTypeDef huart3; // GPS

#define ADXL345_ADDR   (0x53 << 1)
#define ITG3200_ADDR   (0x68 << 1)
#define HMC5883L_ADDR  (0x1E << 1)

#define BME280_ADDR (0x76 << 1)

#define INA226_ADDR       (0x40 << 1)
//bme280
int32_t t_fine;

uint16_t dig_T1;
int16_t dig_T2, dig_T3;
uint16_t dig_P1;
int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;

uint8_t dig_H1, dig_H3;
int16_t dig_H2, dig_H4, dig_H5;
int8_t dig_H6;

float temperature, pressure, humidity, altitude;

//INA226
#define INA226_CONFIG     0x00
#define INA226_SHUNT_V    0x01
#define INA226_BUS_V      0x02
#define INA226_POWER      0x03
#define INA226_CURRENT    0x04
#define INA226_CALIB      0x05

float bus_voltage_V = 0.0f;
float shunt_voltage_mV = 0.0f;
float current_A = 0.0f;
float power_W = 0.0f;
//GPS
char gps_line[120];
uint8_t gps_char;
uint8_t gps_index = 0;


//GPS

float acc_x_g, acc_y_g, acc_z_g;
float gyro_x_dps, gyro_y_dps, gyro_z_dps;
float mag_x, mag_y, mag_z;

float roll, pitch, yaw;

float gyro_x_offset = 0;
float gyro_y_offset = 0;
float gyro_z_offset = 0;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

I2S_HandleTypeDef hi2s3;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 10);
    return ch;
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2S3_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART3_UART_Init(void);
void MX_USB_HOST_Process(void);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void ADXL345_Init(void)
{
    uint8_t data;

    data = 0x08;
    HAL_I2C_Mem_Write(&hi2c2, ADXL345_ADDR, 0x2D, 1, &data, 1, 100);

    data = 0x08;
    HAL_I2C_Mem_Write(&hi2c2, ADXL345_ADDR, 0x31, 1, &data, 1, 100);
}

void ITG3200_Init(void)
{
    uint8_t data;

    data = 0x80;
    HAL_I2C_Mem_Write(&hi2c2, ITG3200_ADDR, 0x3E, 1, &data, 1, 100);
    HAL_Delay(100);

    data = 0x00;
    HAL_I2C_Mem_Write(&hi2c2, ITG3200_ADDR, 0x3E, 1, &data, 1, 100);

    data = 0x07;
    HAL_I2C_Mem_Write(&hi2c2, ITG3200_ADDR, 0x15, 1, &data, 1, 100);

    data = 0x1E;
    HAL_I2C_Mem_Write(&hi2c2, ITG3200_ADDR, 0x16, 1, &data, 1, 100);
}

void HMC5883L_Init(void)
{
    uint8_t data;

    data = 0x70;
    HAL_I2C_Mem_Write(&hi2c2, HMC5883L_ADDR, 0x00, 1, &data, 1, 100);

    data = 0x20;
    HAL_I2C_Mem_Write(&hi2c2, HMC5883L_ADDR, 0x01, 1, &data, 1, 100);

    data = 0x00;
    HAL_I2C_Mem_Write(&hi2c2, HMC5883L_ADDR, 0x02, 1, &data, 1, 100);
}

void ADXL345_Read(void)
{
    uint8_t buffer[6];
    int16_t ax, ay, az;

    HAL_I2C_Mem_Read(&hi2c2, ADXL345_ADDR, 0x32, 1, buffer, 6, 100);

    ax = (int16_t)((buffer[1] << 8) | buffer[0]);
    ay = (int16_t)((buffer[3] << 8) | buffer[2]);
    az = (int16_t)((buffer[5] << 8) | buffer[4]);

    acc_x_g = ax * 0.0039f;
    acc_y_g = ay * 0.0039f;
    acc_z_g = az * 0.0039f;
}

void ITG3200_Read(void)
{
    uint8_t buffer[6];
    int16_t gx, gy, gz;

    HAL_I2C_Mem_Read(&hi2c2, ITG3200_ADDR, 0x1D, 1, buffer, 6, 100);

    gx = (int16_t)((buffer[0] << 8) | buffer[1]);
    gy = (int16_t)((buffer[2] << 8) | buffer[3]);
    gz = (int16_t)((buffer[4] << 8) | buffer[5]);

    gyro_x_dps = (gx / 14.375f) - gyro_x_offset;
    gyro_y_dps = (gy / 14.375f) - gyro_y_offset;
    gyro_z_dps = (gz / 14.375f) - gyro_z_offset;
}

void HMC5883L_Read(void)
{
    uint8_t buffer[6];
    int16_t mx, my, mz;

    HAL_I2C_Mem_Read(&hi2c2, HMC5883L_ADDR, 0x03, 1, buffer, 6, 100);

    mx = (int16_t)((buffer[0] << 8) | buffer[1]);
    mz = (int16_t)((buffer[2] << 8) | buffer[3]);
    my = (int16_t)((buffer[4] << 8) | buffer[5]);

    mag_x = mx;
    mag_y = my;
    mag_z = mz;
}

void IMU_Update(void)
{
    ADXL345_Read();
    ITG3200_Read();
    HMC5883L_Read();

    roll = atan2f(acc_y_g, acc_z_g) * 180.0f / M_PI;

    pitch = atan2f(-acc_x_g,
                   sqrtf(acc_y_g * acc_y_g + acc_z_g * acc_z_g))
                   * 180.0f / M_PI;

    yaw = atan2f(mag_y, mag_x) * 180.0f / M_PI;

    if (yaw < 0)
    {
        yaw += 360.0f;
    }
}





//BME280

uint8_t BME280_Read8(uint8_t reg)
{
    uint8_t data;
    HAL_I2C_Mem_Read(&hi2c2, BME280_ADDR, reg, 1, &data, 1, 100);
    return data;
}

uint16_t BME280_Read16_LE(uint8_t reg)
{
    uint8_t data[2];
    HAL_I2C_Mem_Read(&hi2c2, BME280_ADDR, reg, 1, data, 2, 100);
    return (uint16_t)(data[1] << 8 | data[0]);
}

void BME280_Write8(uint8_t reg, uint8_t value)
{
    HAL_I2C_Mem_Write(&hi2c2, BME280_ADDR, reg, 1, &value, 1, 100);
}

void BME280_ReadCalibration(void)
{
    dig_T1 = BME280_Read16_LE(0x88);
    dig_T2 = (int16_t)BME280_Read16_LE(0x8A);
    dig_T3 = (int16_t)BME280_Read16_LE(0x8C);

    dig_P1 = BME280_Read16_LE(0x8E);
    dig_P2 = (int16_t)BME280_Read16_LE(0x90);
    dig_P3 = (int16_t)BME280_Read16_LE(0x92);
    dig_P4 = (int16_t)BME280_Read16_LE(0x94);
    dig_P5 = (int16_t)BME280_Read16_LE(0x96);
    dig_P6 = (int16_t)BME280_Read16_LE(0x98);
    dig_P7 = (int16_t)BME280_Read16_LE(0x9A);
    dig_P8 = (int16_t)BME280_Read16_LE(0x9C);
    dig_P9 = (int16_t)BME280_Read16_LE(0x9E);

    dig_H1 = BME280_Read8(0xA1);
    dig_H2 = (int16_t)BME280_Read16_LE(0xE1);
    dig_H3 = BME280_Read8(0xE3);

    uint8_t e4 = BME280_Read8(0xE4);
    uint8_t e5 = BME280_Read8(0xE5);
    uint8_t e6 = BME280_Read8(0xE6);

    dig_H4 = (int16_t)((e4 << 4) | (e5 & 0x0F));
    dig_H5 = (int16_t)((e6 << 4) | (e5 >> 4));
    dig_H6 = (int8_t)BME280_Read8(0xE7);
}

void BME280_Init(void)
{
    BME280_ReadCalibration();

    BME280_Write8(0xF2, 0x01); // humidity oversampling x1
    BME280_Write8(0xF4, 0x27); // temp x1, pressure x1, normal mode
    BME280_Write8(0xF5, 0xA0); // standby 1000 ms
}

void BME280_ReadData(void)
{
    uint8_t data[8];

    HAL_I2C_Mem_Read(&hi2c2, BME280_ADDR, 0xF7, 1, data, 8, 100);

    int32_t adc_P = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | (data[2] >> 4);
    int32_t adc_T = ((int32_t)data[3] << 12) | ((int32_t)data[4] << 4) | (data[5] >> 4);
    int32_t adc_H = ((int32_t)data[6] << 8) | data[7];

    int32_t var1, var2;

    var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * dig_T2) >> 11;
    var2 = (((((adc_T >> 4) - dig_T1) * ((adc_T >> 4) - dig_T1)) >> 12) * dig_T3) >> 14;

    t_fine = var1 + var2;
    temperature = ((t_fine * 5 + 128) >> 8) / 100.0f;

    int64_t pvar1, pvar2, p;
    pvar1 = ((int64_t)t_fine) - 128000;
    pvar2 = pvar1 * pvar1 * dig_P6;
    pvar2 = pvar2 + ((pvar1 * dig_P5) << 17);
    pvar2 = pvar2 + (((int64_t)dig_P4) << 35);
    pvar1 = ((pvar1 * pvar1 * dig_P3) >> 8) + ((pvar1 * dig_P2) << 12);
    pvar1 = (((((int64_t)1) << 47) + pvar1)) * dig_P1 >> 33;

    if (pvar1 == 0)
    {
        pressure = 0;
    }
    else
    {
        p = 1048576 - adc_P;
        p = (((p << 31) - pvar2) * 3125) / pvar1;
        pvar1 = (((int64_t)dig_P9) * (p >> 13) * (p >> 13)) >> 25;
        pvar2 = (((int64_t)dig_P8) * p) >> 19;
        p = ((p + pvar1 + pvar2) >> 8) + (((int64_t)dig_P7) << 4);

        pressure = (p / 256.0f) / 100.0f; // hPa
    }

    int32_t h;
    h = t_fine - 76800;
    h = (((((adc_H << 14) - (((int32_t)dig_H4) << 20) -
            (((int32_t)dig_H5) * h)) + 16384) >> 15) *
         (((((((h * dig_H6) >> 10) *
              (((h * dig_H3) >> 11) + 32768)) >> 10) + 2097152) *
            dig_H2 + 8192) >> 14));

    h = h - (((((h >> 15) * (h >> 15)) >> 7) * dig_H1) >> 4);

    if (h < 0) h = 0;
    if (h > 419430400) h = 419430400;

    humidity = (h >> 12) / 1024.0f;

    altitude = 44330.0f * (1.0f - powf(pressure / 1013.25f, 0.1903f));
}


//INA226
void INA226_WriteReg(uint8_t reg, uint16_t value)
{
    uint8_t data[2];

    data[0] = value >> 8;
    data[1] = value & 0xFF;

    HAL_I2C_Mem_Write(&hi2c2, INA226_ADDR, reg, 1, data, 2, 100);
}

uint16_t INA226_ReadReg(uint8_t reg)
{
    uint8_t data[2];

    HAL_I2C_Mem_Read(&hi2c2, INA226_ADDR, reg, 1, data, 2, 100);

    return (uint16_t)((data[0] << 8) | data[1]);
}

void INA226_Init(void)
{
    // Average 16, bus/shunt conversion 1.1ms, continuous mode
    INA226_WriteReg(INA226_CONFIG, 0x4527);

    // Calibration value
    // Bu değer 0.1 ohm shunt ve yaklaşık 1 mA current_LSB varsayımı içindir
    INA226_WriteReg(INA226_CALIB, 512);
}

void INA226_ReadData(void)
{
    int16_t raw_shunt;
    uint16_t raw_bus;

    raw_shunt = (int16_t)INA226_ReadReg(INA226_SHUNT_V);
    raw_bus   = INA226_ReadReg(INA226_BUS_V);

    bus_voltage_V = raw_bus * 0.00125f;

    // INA226 shunt voltage LSB = 2.5 uV
    float shunt_voltage_V = raw_shunt * 0.0000025f;
    shunt_voltage_mV = shunt_voltage_V * 1000.0f;

    // R100 = 0.1 ohm
    current_A = shunt_voltage_V / 0.1f;

    power_W = bus_voltage_V * current_A;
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
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_USB_HOST_Init();
  MX_USART2_UART_Init();
  MX_I2C2_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  ADXL345_Init();
  ITG3200_Init();
  HMC5883L_Init();

  BME280_Init();

  INA226_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    MX_USB_HOST_Process();

    /* USER CODE BEGIN 3 */


	 //GPS
	    if (HAL_UART_Receive(&huart3, &gps_char, 1, 10) == HAL_OK)
	    	if (HAL_UART_Receive(&huart3, &gps_char, 1, 10) == HAL_OK)
	    	{
	    	    if (gps_char == '\n')
	    	    {
	    	        gps_line[gps_index] = '\0';

	    	        printf("GPS: %s\r\n", gps_line);

	    	        gps_index = 0;
	    	    }
	    	    else
	    	    {
	    	        if (gps_index < sizeof(gps_line) - 1)
	    	        {
	    	            gps_line[gps_index++] = gps_char;
	    	        }
	    	    }
	    	}
	    HAL_Delay(3000);
	  //IMU
	  IMU_Update();

	  printf("R: %.2f  P: %.2f  Y: %.2f | GX: %.2f  GY: %.2f  GZ: %.2f\r\n",
	         roll, pitch, yaw,
	         gyro_x_dps, gyro_y_dps, gyro_z_dps);


	  //BME280
	    BME280_ReadData();

	    printf("TEMP: %.2f C | PRESS: %.2f hPa | HUM: %.2f %% | ALT: %.2f m\r\n\n\n\n",
	           temperature, pressure, humidity, altitude);

	 //INA226
	    INA226_ReadData();

	      printf("V: %.2f V | I: %.3f A | P: %.3f W | Shunt: %.3f mV\r\n",
	             bus_voltage_V,
	             current_A,
	             power_W,
	             shunt_voltage_mV);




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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief I2S3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S3_Init(void)
{

  /* USER CODE BEGIN I2S3_Init 0 */

  /* USER CODE END I2S3_Init 0 */

  /* USER CODE BEGIN I2S3_Init 1 */

  /* USER CODE END I2S3_Init 1 */
  hi2s3.Instance = SPI3;
  hi2s3.Init.Mode = I2S_MODE_MASTER_TX;
  hi2s3.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s3.Init.DataFormat = I2S_DATAFORMAT_16B;
  hi2s3.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
  hi2s3.Init.AudioFreq = I2S_AUDIOFREQ_96K;
  hi2s3.Init.CPOL = I2S_CPOL_LOW;
  hi2s3.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S3_Init 2 */

  /* USER CODE END I2S3_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS_I2C_SPI_GPIO_Port, CS_I2C_SPI_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin
                          |Audio_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : CS_I2C_SPI_Pin */
  GPIO_InitStruct.Pin = CS_I2C_SPI_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CS_I2C_SPI_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PDM_OUT_Pin */
  GPIO_InitStruct.Pin = PDM_OUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(PDM_OUT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BOOT1_Pin */
  GPIO_InitStruct.Pin = BOOT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BOOT1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD4_Pin LD3_Pin LD5_Pin LD6_Pin
                           Audio_RST_Pin */
  GPIO_InitStruct.Pin = LD4_Pin|LD3_Pin|LD5_Pin|LD6_Pin
                          |Audio_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_OverCurrent_Pin */
  GPIO_InitStruct.Pin = OTG_FS_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_FS_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : Audio_SCL_Pin Audio_SDA_Pin */
  GPIO_InitStruct.Pin = Audio_SCL_Pin|Audio_SDA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : MEMS_INT2_Pin */
  GPIO_InitStruct.Pin = MEMS_INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MEMS_INT2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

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

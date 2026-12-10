#include "bmi088.h"

// 已经定义并外部声明，可以在所有文件里用
bmi088_struct bmi088_data;

/* ---------------------------------------------------------------------------
 * SPI4 互斥锁
 * hspi4 / CS_ACC 同时被两个上下文使用：
 *   1) EXTI 中断（优先级 1）：bmi088_acc_read / bmi088_gyro_read
 *   2) 主循环：bmi088_temp_ctrl
 * HAL 的阻塞式 HAL_SPI_TransmitReceive() 不可重入，抢占时后到的那次会立刻
 * 返回 HAL_BUSY，而 rx[] 保持全 0 —— 角速度/加速度瞬间变成 0，姿态解算会
 * 跳变；而且两个函数都是无条件拉 CS 的，会把对方正在传输的一帧截断。
 * 这里用一把软件锁保证同一时刻只有一个上下文在总线上，抢不到就放弃本次
 * 采样（保留上一次的有效数据），绝不产生半帧。
 * ------------------------------------------------------------------------- */
static volatile uint8_t bmi088_spi_busy = 0;

static uint8_t bmi088_spi_acquire(void)
{
	if (bmi088_spi_busy != 0U)
	{
		return 0U;     /* 总线被另一个上下文占用，本次放弃 */
	}
	bmi088_spi_busy = 1U;
	return 1U;
}

static void bmi088_spi_release(void)
{
	bmi088_spi_busy = 0U;
}

/* 量程换算系数表。
 * 原来用 pow() 现场算，pow() 是双精度软件浮点（代码约 3 KB，栈开销上百字节），
 * 而 bmi088_acc_read 是在 EXTI 中断里跑的，1 KB 的栈很容易被压爆。
 * 量程只有 4 档加速度 / 5 档陀螺仪，直接查表即可，数值与原公式完全一致：
 *   加速度：pow(2, range+1) * 1.5 * 9.80665 / 32768
 *   陀螺仪：61.0 / pow(2, range) / 1000 * PI / 180
 */
static const float bmi088_acc_lsb_to_ms2[4] =
{
	3.0f  * 9.80665f / 32768.0f,   /* ±3  g */
	6.0f  * 9.80665f / 32768.0f,   /* ±6  g */
	12.0f * 9.80665f / 32768.0f,   /* ±12 g */
	24.0f * 9.80665f / 32768.0f    /* ±24 g */
};

static const float bmi088_gyro_lsb_to_rads[5] =
{
	61.0f / 1.0f / 1000.0f * PI / 180.0f,   /* ±2000 dps */
	61.0f / 2.0f / 1000.0f * PI / 180.0f,   /* ±1000 dps */
	61.0f / 4.0f / 1000.0f * PI / 180.0f,   /* ±500  dps */
	61.0f / 8.0f / 1000.0f * PI / 180.0f,   /* ±250  dps */
	61.0f / 16.0f / 1000.0f * PI / 180.0f   /* ±125  dps */
};

// 初始化
void bmi088_init(bmi088_struct* bmi088, SPI_HandleTypeDef* hspi_ptr, GPIO_TypeDef* GPIO_acc_cs, uint16_t GPIO_PIN_acc_cs, GPIO_TypeDef* GPIO_gyro_cs, uint16_t GPIO_PIN_gyro_cs)
{
	bmi088->hspi_ptr = hspi_ptr;
	bmi088->GPIO_acc_cs = GPIO_acc_cs;
	bmi088->GPIO_PIN_acc_cs = GPIO_PIN_acc_cs;
	bmi088->GPIO_gyro_cs = GPIO_gyro_cs;
	bmi088->GPIO_PIN_gyro_cs = GPIO_PIN_gyro_cs;
	
	//accelermeter config
	//switch accelermeter into SPI mode
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_Delay(10);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
	HAL_Delay(10);
	
	uint8_t acc_softreset[2] = {BMI088_ACC_SOFTRESET, 0xB6};
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, acc_softreset, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_Delay(450);
	
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_Delay(10);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
	HAL_Delay(10);
	
	//switch accelermeter into normal mode
	uint8_t acc_normal_tx[2] = {BMI088_ACC_PWR_CTRL, 0x04};
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, acc_normal_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_Delay(450);

	uint8_t acc_pwr_conf_tx[2] = {BMI088_ACC_PWR_CONF, 0x00};
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, acc_pwr_conf_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_Delay(5);
	
	//config accelermeter data ready interrupt
	
	uint8_t acc_intio_tx[2] = {BMI088_ACC_INT1_IO_CTRL, 0b00000010};
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, acc_intio_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_Delay(100);
	
	uint8_t acc_int_tx[2] = {BMI088_ACC_INT_MAP_DATA, 0b00000100};
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, acc_int_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_Delay(100);
	
	//gyro config
	uint8_t gyro_softreset[2] = {BMI088_GYRO_SOFTRESET, 0xB6};
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, gyro_softreset, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
	HAL_Delay(100);
	
	uint8_t gyro_int_ctrl_tx[2] = {BMI088_GYRO_INT_CTRL, 0x80};
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, gyro_int_ctrl_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
	HAL_Delay(100);
	
	uint8_t gyro_int_io_conf_tx[2] = {BMI088_GYRO_INT3_INT4_IO_CONF, 0X0c};
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, gyro_int_io_conf_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
	HAL_Delay(100);
														
	uint8_t gyro_int_io_tx[2] = {BMI088_GYRO_INT3_INT4_IO_MAP, 0x01};
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, gyro_int_io_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
	HAL_Delay(100);
	
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
}

// 目标温度设置
void bmi088_temp_set(bmi088_struct* bmi088, float temp)
{
	bmi088->temp_target = temp;
}

// 量程设置
void bmi088_range_set(bmi088_struct* bmi088, uint8_t acc_range, uint8_t gyro_range)
{
	bmi088->acc_range = acc_range;
	bmi088->gyro_range = gyro_range;
	
	uint8_t acc_range_tx[2] = {BMI088_ACC_RANGE, acc_range};
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, acc_range_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	HAL_Delay(10);
	
	uint8_t gyro_range_tx[2] = {BMI088_GYRO_RANGE, gyro_range};
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_RESET);
	HAL_SPI_Transmit(bmi088->hspi_ptr, gyro_range_tx, 2, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
	HAL_Delay(10);
}

// 读取加速度计
void bmi088_acc_read(bmi088_struct* bmi088)
{
	uint8_t tx[8] = {	BMI088_ACC_X_LSB | 0x80,
										BMI088_ACC_X_LSB | 0x80,//useless
										BMI088_ACC_X_MSB | 0x80,//useless
										BMI088_ACC_Y_LSB | 0x80,//useless
										BMI088_ACC_Y_MSB | 0x80,//useless
										BMI088_ACC_Z_LSB | 0x80,//useless
										BMI088_ACC_Z_MSB | 0x80,//useless
										0xFF};
	uint8_t rx[8] = {0};
	// 抢总线：抢不到就保留上一次的数据，不要用 HAL_BUSY 换回一堆 0
	if (bmi088_spi_acquire() == 0U) { return; }
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_StatusTypeDef spi_status = HAL_SPI_TransmitReceive(bmi088->hspi_ptr, tx, rx, 8, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	bmi088_spi_release();
	if (spi_status != HAL_OK) { return; }
	bmi088->acc_data.x = rx[2] | (rx[3] << 8);
	bmi088->acc_data.y = rx[4] | (rx[5] << 8);
	bmi088->acc_data.z = rx[6] | (rx[7] << 8);
		
	// 查表代替 pow()，避免在 EXTI 中断里跑双精度软件浮点
	uint8_t acc_idx = (bmi088->acc_range > 3U) ? 3U : bmi088->acc_range;
	float factor = bmi088_acc_lsb_to_ms2[acc_idx];
	bmi088->acc.x = bmi088->acc_data.x * factor;
	bmi088->acc.y = bmi088->acc_data.y * factor;
	bmi088->acc.z = bmi088->acc_data.z * factor;
}

// 读取陀螺仪
void bmi088_gyro_read(bmi088_struct* bmi088)
{
	uint8_t tx[7] = {	BMI088_GYRO_RATE_X_LSB | 0x80,
										BMI088_GYRO_RATE_X_MSB | 0x80,//useless
										BMI088_GYRO_RATE_Y_LSB | 0x80,//useless
										BMI088_GYRO_RATE_Y_MSB | 0x80,//useless
										BMI088_GYRO_RATE_Z_LSB | 0x80,//useless
										BMI088_GYRO_RATE_Z_MSB | 0x80,//useless
										0xFF};
	uint8_t rx[7] = {0};
	// 抢总线：抢不到就保留上一次的数据，不要用 HAL_BUSY 换回一堆 0
	if (bmi088_spi_acquire() == 0U) { return; }
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_RESET);
	HAL_StatusTypeDef spi_status = HAL_SPI_TransmitReceive(bmi088->hspi_ptr, tx, rx, 7, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_gyro_cs, bmi088->GPIO_PIN_gyro_cs, GPIO_PIN_SET);
	bmi088_spi_release();
	if (spi_status != HAL_OK) { return; }
	bmi088->gyro_rate_data.x = rx[1] | (rx[2] << 8);
	bmi088->gyro_rate_data.y = rx[3] | (rx[4] << 8);
	bmi088->gyro_rate_data.z = rx[5] | (rx[6] << 8);
	
	float factor = bmi088_gyro_lsb_to_rads[(bmi088->gyro_range > 4U) ? 4U : bmi088->gyro_range];
	bmi088->gyro_rate.x = bmi088->gyro_rate_data.x * factor;
	bmi088->gyro_rate.y = bmi088->gyro_rate_data.y * factor;
	bmi088->gyro_rate.z = bmi088->gyro_rate_data.z * factor;
}

// 控制温度（由于函数里写的默认标签，配置时就不命名用户标签了）
void bmi088_temp_ctrl(bmi088_struct* bmi088)
{
	uint8_t tx[4]= {	BMI088_ACC_TEMP_MSB | 0x80,
										0xFF,
										0xFF,
										0xFF};
	uint8_t rx[4] = {0};
	// 主循环里测温，和 EXTI 里的 IMU 读取共用 SPI4，必须抢锁
	if (bmi088_spi_acquire() == 0U) { return; }
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_RESET);
	HAL_StatusTypeDef spi_status = HAL_SPI_TransmitReceive(bmi088->hspi_ptr, tx, rx, 4, 50);
	HAL_GPIO_WritePin(bmi088->GPIO_acc_cs, bmi088->GPIO_PIN_acc_cs, GPIO_PIN_SET);
	bmi088_spi_release();
	if (spi_status != HAL_OK) { return; }   // 读失败就保持上一次的加热状态
	int16_t temp_uint11 = ((int16_t)rx[2] << 3) | ((int16_t)rx[3] >> 5);
	int16_t temp_int11 = 0;
	if(temp_uint11 > 1023)
	{
		temp_int11 = (int16_t)temp_uint11 - 2048;
	}
	else
	{
		temp_int11 = (int16_t) temp_uint11;
	}
	bmi088->temp = (float)temp_int11 * 0.125 + 23;
	
	if(bmi088->temp < bmi088->temp_target)
	{
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_9, GPIO_PIN_SET);
	}
	else
	{
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_9, GPIO_PIN_RESET);
	}
}
// 空函数，留给DMA扩展用的
void bmi088_txrxCplt_callback()
{
}
// acc读完中断回调
void bmi088_acc_ready_callback(bmi088_struct* bmi088)
{
	bmi088_acc_read(bmi088);
}
// gyro读完中断回调
void bmi088_gyro_ready_callback(bmi088_struct* bmi088)
{
	bmi088_gyro_read(bmi088);
}
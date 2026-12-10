#include "gm6020.h"

// 准备发送结构体存放发送设置，为了每次不重配浪费内存，放到静态变量里去
static FDCAN_TxHeaderTypeDef tx_header = {0};
// GM6020电机初始化函数
void GM6020_Init(FDCAN_HandleTypeDef *hfdcan)
{// 配置滤波器
    FDCAN_FilterTypeDef filter = {0};
    filter.IdType = FDCAN_STANDARD_ID;
	filter.FilterIndex = 0;
	filter.FilterType = FDCAN_FILTER_MASK;
	filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	filter.FilterID1 = 0x200;// 基准ID ID1~7->0x205~0x20B
	filter.FilterID2 = 0x7F0;// 掩码

	/* 不匹配的帧和远程帧一律丢弃。
	 * 以前 hfdcan1.Init.StdFiltersNbr = 0，标准滤波器根本不生效（LSS=0），
	 * FIFO0 实际上在收总线上的所有帧，任何节点发来的 DLC>8 报文都会进来。*/
	HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT,
	                             FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

	if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
	{
		Error_Handler();   /* 滤波器没配好就不要再跑，否则收到的是无过滤数据 */
	}
    // 发送帧头
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = FDCAN_DLC_BYTES_8;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;
    // 启动CAN
	if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
	{
		Error_Handler();
	}
	// 启动FIFO收到新值的中断
	if (HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
}

// GM6020电机解包函数
// 输入CAN接收报文，输出电机结构体中的电机反馈数据
void GM6020_Decode(uint8_t *rx_data, GM6020_Motor *motor)
{// 预处理，拼接数据
    uint16_t raw_angle = (uint16_t)rx_data[0] << 8 | (uint16_t)rx_data[1];// 机械角度
    // 每一次把现在的角度减去之前的，要判断差值是不是临界，临界了要额外处理，否则直接累积差值
    int16_t angle_diff = (int16_t)(raw_angle - motor->last_angle);
    // 正转临界 8191->0
    if (angle_diff < (-ANGLE_RANGE - 1) / 2)
    {motor->total_angle_pulse += ANGLE_RANGE + angle_diff;
    }
    // 反转临界 0->8191
    else if (angle_diff > (ANGLE_RANGE + 1) / 2)
    {motor->total_angle_pulse -= ANGLE_RANGE - angle_diff;
    }
    // 圈内
    else 
    {motor->total_angle_pulse += angle_diff;
    }
    // 更新上次角度
    motor->last_angle = raw_angle;

    int16_t raw_speed = rx_data[2] << 8 | rx_data[3]; // 转速
    int16_t raw_current = (uint16_t)rx_data[4] << 8 | (uint16_t)rx_data[5]; // 实际转矩电流
    // 数值缩放
    motor->feedback.angle_degree = raw_angle * 360.0f / 8192.0f;
    motor->feedback.total_angle_degree = motor->total_angle_pulse * 360.0f / 8192.0f;
    motor->feedback.speed_rpm = raw_speed;
    motor->feedback.current_ampere = raw_current * 20.0f / 16384.0f;
    motor->feedback.temp = rx_data[6];
}

// GM6020电机驱动函数（电压控制）
// 传入目标电压，自动打包成8字节CAN报文发送
void GM6020_Voltage_SendAll(FDCAN_HandleTypeDef *hfdcan, GM6020_Motor *motors, uint8_t num)
{// 准备两个 8 字节存放报文，分别对应 0x1FF 和 0x2FF 报文的数据区，全部初始化
    uint8_t _1FF_tx_data[CAN_DATA_COUNT] = {0}; // 装1~4号电机
    uint8_t _2FF_tx_data[CAN_DATA_COUNT] = {0}; // 装5~7号电机
    // 设置两个标志位
    uint8_t _1FF_tx_flag = 0;
    uint8_t _2FF_tx_flag = 0;

    // 遍历所有电机，进行数据拼包
    for (int i = 0; i < num; i++)
    {// 取出电压,output是PID最终计算值
        int16_t vol = motors[i].output_voltage;
        // 检查电压并防止溢出，传入电压设为电机目标电压
        if (vol < TARGET_VOLTAGE_MIN)
        {vol = TARGET_VOLTAGE_MIN;
        }
        else if (vol > TARGET_VOLTAGE_MAX)
        {vol = TARGET_VOLTAGE_MAX;
        }
        // 取出ID
        uint8_t id = motors[i].motor_ID;
        // 根据电机ID决定发送的标识符和数据槽位
        if (id >= 1 && id <= 4)
        {_1FF_tx_flag = 1;
            // 计算电机ID对应的偏移量 ID1->0 ID2->2 ID3->4 ID4->6
            uint8_t offset = (id - 1) * 2;
            // 存入对应的数据槽位
            _1FF_tx_data[offset] = (uint16_t)vol >> 8; // 高8位
            _1FF_tx_data[offset + 1] = (uint16_t)vol & 0xFF;// 低8位
        }
        else if (id >= 5 && id <= 7)
        {_2FF_tx_flag = 1;
            // 计算电机ID对应的偏移量 ID5->0 ID6->2 ID7->4
            uint8_t offset = (id - 5) * 2;
            // 存入对应的数据槽位
            _2FF_tx_data[offset] = (uint16_t)vol >> 8; // 高8位
            _2FF_tx_data[offset + 1] = (uint16_t)vol & 0xFF;// 低8位
        }
        // 非法ID直接进行下一轮
    }

    // CAN发送数据,按需发送,在发送前赋ID
    // 邮箱为空时发送
    if (_1FF_tx_flag && HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) > 0)
    {tx_header.Identifier = 0X1FF;
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, _1FF_tx_data);
    }
    if (_2FF_tx_flag && HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) > 0)
    {tx_header.Identifier = 0X2FF;
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, _2FF_tx_data);
    }
}
// GM6020电机驱动函数（电流控制）

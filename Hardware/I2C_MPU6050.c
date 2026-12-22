#include "stm32f10x.h"
#include "MPU6050_Reg.h"
#include "I2C_MPU6050.h"


#define MPU6050_ADDRESS		0xD0		//MPU6050的I2C从机地址（7位0x68左移1位，最低位留给R/W）

/**
 * ================================================================
 * [驱动层-内部] I2C1引脚初始化（static，与MPU6050无关，协议层）
 * ================================================================
 */
static void I2C_GPIO_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB , ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO  , ENABLE);   // 重映射前必须先开AFIO时钟
    GPIO_PinRemapConfig(GPIO_Remap_I2C1, ENABLE);             // 默认PB6/PB7被右电机占用，必须重映射

    GPIO_InitTypeDef    GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;            // 复用开漏，I2C硬件特性要求
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**
 * ================================================================
 * [驱动层-内部] I2C1总线协议参数初始化（static，与MPU6050无关，协议层）
 * ================================================================
 */
static void I2C1_Protocol_Init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);

    I2C_InitTypeDef I2C_InitStructure;
    I2C_InitStructure.I2C_ClockSpeed            = 400000;                    // 标准模式400kHz，调试阶段优先稳定性
    I2C_InitStructure.I2C_Mode                  = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle             = I2C_DutyCycle_2;           // 标准模式占空比，快速模式才需要16_9
    I2C_InitStructure.I2C_OwnAddress1           = 0x00;                      // STM32作为主机，这个值不会被实际用到
    I2C_InitStructure.I2C_Ack                   = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress   = I2C_AcknowledgedAddress_7bit;

    I2C_Init(I2C1, &I2C_InitStructure);
    I2C_Cmd(I2C1, ENABLE);
}

/**
 * ================================================================
 * [驱动层-内部] I2C事件等待（static，带超时保护）
 * ================================================================
 */
static void MPU6050_WaitEvent(uint32_t I2C_EVENT)
{
    uint32_t Timeout = 10000;
    while(I2C_CheckEvent(I2C1, I2C_EVENT) != SUCCESS)
    {
        Timeout--;
        if(Timeout == 0) break;   // 超时强制跳出，不死等
    }
}

/**
 * ================================================================
 * [驱动层-内部] MPU6050写寄存器（static）
 * ================================================================
 */
static void MPU6050_WriteReg(uint8_t reg, uint8_t data)
{
    I2C_GenerateSTART(I2C1, ENABLE);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT);                          // EV5

    I2C_Send7bitAddress(I2C1, MPU6050_ADDRESS, I2C_Direction_Transmitter);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);            // EV6

    I2C_SendData(I2C1, reg);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTING);                    // EV8

    I2C_SendData(I2C1, data);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED);                     // EV8_2，确认真的发完了

    I2C_GenerateSTOP(I2C1, ENABLE);
}

/**
 * ================================================================
 * [驱动层-内部] MPU6050读寄存器（static，本模块最复杂的部分）
 * ================================================================
 */
static uint8_t MPU6050_ReadReg(uint8_t reg)
{
    I2C_GenerateSTART(I2C1, ENABLE);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT);

    I2C_Send7bitAddress(I2C1, MPU6050_ADDRESS, I2C_Direction_Transmitter);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);

    I2C_SendData(I2C1, reg);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTING);

    /* Restart：换方向必须重新START，第一版代码遗漏过这一步 */
    I2C_GenerateSTART(I2C1, ENABLE);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT);

    I2C_Send7bitAddress(I2C1, MPU6050_ADDRESS, I2C_Direction_Receiver);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED);

    /* 单字节读取特殊时序：必须在等待接收之前就提前处理好 */
    I2C_AcknowledgeConfig(I2C1, DISABLE);  // 提前关闭ACK
    I2C_GenerateSTOP(I2C1, ENABLE);        // 提前申请STOP

    MPU6050_WaitEvent(I2C_EVENT_MASTER_BYTE_RECEIVED);   // 先等数据真正到达(EV7)
    uint8_t Data = I2C_ReceiveData(I2C1);                // 再读出来

    I2C_AcknowledgeConfig(I2C1, ENABLE);   // 恢复ACK，避免影响以后的多字节读取
    return Data;
}

/**
 * ================================================================
 * [驱动层-内部] MPU6050寄存器配置（static，设备层，专属于MPU6050）
 * ================================================================
 */
static void MPU6050_Init(void)
{
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);
    MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);

    MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x04);
    MPU6050_WriteReg(MPU6050_CONFIG, 0x04);
    
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);
    MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x00);

// MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x10);   // 备选：±1000°/s
// MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x10);  // 备选：±8g
}

/**
 * ================================================================
 * [驱动层] I2C/MPU6050初始化（对外Action接口）
 * ================================================================
 */
void I2C_MPU6050_Init(void)
{
    I2C_GPIO_Init();
    I2C1_Protocol_Init();
    MPU6050_Init();
}

/**
 * ================================================================
 * [驱动层] 获取MPU6050设备ID（对外Get接口，验证通信用）
 * ================================================================
 */
uint8_t MPU6050_GetID(void)
{
    return MPU6050_ReadReg(MPU6050_WHO_AM_I);
}



/**
 * ================================================================
 * [驱动层] 获取六轴原始数据（对外Get接口）
 * ================================================================
 */


void MPU6050_GetData(MPU6050_Info* Data)
{
    uint8_t buf[14];
    
    // 发送起始寄存器地址0x3B（AccX_H）
    I2C_GenerateSTART(I2C1, ENABLE);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT);
    
    I2C_Send7bitAddress(I2C1, MPU6050_ADDRESS, I2C_Direction_Transmitter);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);
    
    I2C_SendData(I2C1, 0x3B);  // AccX_H起始地址
    MPU6050_WaitEvent(I2C_EVENT_MASTER_BYTE_TRANSMITTED);
    
    // Restart，切换为接收模式
    I2C_GenerateSTART(I2C1, ENABLE);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_MODE_SELECT);
    
    I2C_Send7bitAddress(I2C1, MPU6050_ADDRESS, I2C_Direction_Receiver);
    MPU6050_WaitEvent(I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED);
    
    // 连续读14个字节
    for(int i = 0; i < 14; i++)
    {
        if(i == 13)  // 最后一个字节前关闭ACK
        {
            I2C_AcknowledgeConfig(I2C1, DISABLE);
            I2C_GenerateSTOP(I2C1, ENABLE);
        }
        MPU6050_WaitEvent(I2C_EVENT_MASTER_BYTE_RECEIVED);
        buf[i] = I2C_ReceiveData(I2C1);
    }
    
    I2C_AcknowledgeConfig(I2C1, ENABLE);
    
    // 拼接数据
    Data->AccX  = (int16_t)(buf[0]  << 8 | buf[1]);
    Data->AccY  = (int16_t)(buf[2]  << 8 | buf[3]);
    Data->AccZ  = (int16_t)(buf[4]  << 8 | buf[5]);
    // buf[6]/buf[7] 是温度，跳过
    Data->GyroX = (int16_t)(buf[8]  << 8 | buf[9]);
    Data->GyroY = (int16_t)(buf[10] << 8 | buf[11]);
    Data->GyroZ = (int16_t)(buf[12] << 8 | buf[13]);
}


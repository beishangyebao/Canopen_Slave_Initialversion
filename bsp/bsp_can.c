#include "bsp_can.h"
#include "stm32f10x.h"
#include "canfestival.h"
#include "TestSlave.h" 


#define ID_G4_FEEDBACK 0x011 
extern uint32_t GetTick(void); 


// 引用看门狗时间戳变量 
volatile uint32_t g_last_g4_heartbeat_time;
// 引用 G4 故障状态变量
extern volatile uint8_t g_g4_fault_status;


/* CANOPEN字典 */

extern CO_Data TestSlave_Data;

 
static void gpio_config(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;	
	/* 开启GPIO时钟 */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
	
	/* CAN_RX */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOA, &GPIO_InitStructure);	
	/* CAN_TX */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
}



static void nvic_config(void)
{
	NVIC_InitTypeDef NVIC_InitStructure;

	/* 设置CAN接收中断，先占优先级2，从站优先级2 */
	NVIC_InitStructure.NVIC_IRQChannel = USB_LP_CAN1_RX0_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	/* 初始化中断 */
	NVIC_Init(&NVIC_InitStructure);
}

 

static void can_filter_config(void)
{
	CAN_FilterInitTypeDef CAN_FilterInitStructure;
	/* 配置过滤器0组，配置成标准标识符且低7位都为0时接受 */
	CAN_FilterInitStructure.CAN_FilterNumber = 0; /* 设置过滤器组0 */
	CAN_FilterInitStructure.CAN_FilterMode = CAN_FilterMode_IdMask; /* 屏蔽模式 */
	CAN_FilterInitStructure.CAN_FilterScale = CAN_FilterScale_32bit; /* 32位模式 */
	CAN_FilterInitStructure.CAN_FilterMaskIdHigh = 0x0000; /* 在CANOpen中标准标识符的低7位表示节点ID */
	CAN_FilterInitStructure.CAN_FilterMaskIdLow = 0x0004; /* 在CANOpen中只用标准标识符，数据帧/远程帧都有 */
	CAN_FilterInitStructure.CAN_FilterIdHigh = 0x0000; /* 主节点ID为0 */
	CAN_FilterInitStructure.CAN_FilterIdLow = 0x0000; /* 标准帧 */
	CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0; /* 过滤器关联到FIFO0 */
	CAN_FilterInitStructure.CAN_FilterActivation = ENABLE; /* 使能过滤器 */
	CAN_FilterInit(&CAN_FilterInitStructure);

}

 
void bsp_can_init(void)
{
	CAN_InitTypeDef CAN_InitStructure;
	/* 配置IO */
	gpio_config();
	/* 中断嵌套控制器配置 */
	nvic_config();
	/* 配置CAN总线时钟 */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);
	/* CAN1默认参数 */
	CAN_DeInit(CAN1);

	
	/* 将结构体填入默认参数 */
	CAN_StructInit(&CAN_InitStructure);
	/* 关闭时间触发模式 */
	CAN_InitStructure.CAN_TTCM = DISABLE;
	/* 关闭自动离线管理 */
	CAN_InitStructure.CAN_ABOM = ENABLE;
	/* 关闭自动唤醒 */
	CAN_InitStructure.CAN_AWUM = ENABLE;
	/* 自动重传 */
	CAN_InitStructure.CAN_NART = DISABLE;
	/* 禁止FIFO溢出时覆盖原报文 */
	CAN_InitStructure.CAN_RFLM = DISABLE;
	/* 关闭优先级取决于ID */
	CAN_InitStructure.CAN_TXFP = DISABLE;
	/* 正常模式 */
	CAN_InitStructure.CAN_Mode = CAN_Mode_Normal;
	/* 设置波特率:36MHz/3/(1+5+6)=1mbps */
	CAN_InitStructure.CAN_SJW = CAN_SJW_1tq;
	CAN_InitStructure.CAN_BS1 = CAN_BS1_6tq;
	CAN_InitStructure.CAN_BS2 = CAN_BS2_5tq;
	CAN_InitStructure.CAN_Prescaler = 3;

	
	/* 初始化CAN总线 */
	CAN_Init(CAN1, &CAN_InitStructure);
	/* CAN总线过滤器配置 */
	can_filter_config();
	/* 接收挂起中断 */
	CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);

}


/* can总线接收中断回调函数 */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
    CanRxMsg message;
    Message Rx_Message;

    /* 1. 接收 CAN 消息 */
    CAN_Receive(CAN1, CAN_FIFO0, &message);

    /*                  私有协议拦截区                       */
    if (message.StdId == ID_G4_FEEDBACK)
    {
        // 1. 喂狗：收到消息了，更新时间戳
        g_last_g4_heartbeat_time = GetTick(); 
        
        // 2. 解析 G4 发来的状态 (Byte 0)
        uint8_t status_byte = message.Data[0];
        // 如果 G4 说它故障了 ( Bit0=1 代表故障)
        g_g4_fault_status = (status_byte & 0x01) ? 1 : 0;

        // 3. 解析当前模式 (Byte 1)
        uint8_t mode = message.Data[1];

        // 4. 解析实际力矩 (Byte 2-3)
        int16_t act_trq = (int16_t)(message.Data[2] | (message.Data[3] << 8));

        // 5. 解析实际数值 (位置或速度) (Byte 4-7)
        int32_t act_main = (int32_t)(message.Data[4] | (message.Data[5] << 8) | 
                                     (message.Data[6] << 16) | (message.Data[7] << 24));

        // 6. 更新对象字典
        // 使用 setODentry 会自动触发 TPDO 发送给主站
        UNS32 size4 = 4;
        UNS32 size2 = 2;

        // 始终更新力矩 (0x6077 Actual Torque)
        setODentry(&TestSlave_Data, 0x6077, 0x00, &act_trq, &size2, 1);

        // 根据模式更新对应的实际值
        if (mode == 1) { 
            // 位置模式 -> 更新 0x6064 (Actual Position)
            setODentry(&TestSlave_Data, 0x6064, 0x00, &act_main, &size4, 1);
        } 
        else { 
            // 速度/力矩模式 -> 更新 0x606C (Actual Velocity)
            // 注意：力矩模式下通常也看速度反馈
            setODentry(&TestSlave_Data, 0x606C, 0x00, &act_main, &size4, 1);
        }

        // 7. 直接返回！不要让代码往下跑了！
        // 因为这是私有协议，CANFestival 认不出来，也没必要让它处理。
        return; 
    }

    /*                 标准 CANopen 协议放行区                       */
    
    // 只有非 G4 反馈的报文（即主站发来的），才会被打包给协议栈
    Rx_Message.cob_id = message.StdId; 
    Rx_Message.rtr = (message.RTR == CAN_RTR_DATA) ? 0 : 1; 
    Rx_Message.len = message.DLC; 
    memcpy(Rx_Message.data, message.Data, message.DLC); 
    
    // 交给 CANFestival 处理 
    canDispatch(&TestSlave_Data, &Rx_Message);
}




/*原版接收中断：
void USB_LP_CAN1_RX0_IRQHandler(void)
{
	CanRxMsg message;
	Message Rx_Message;
	CAN_Receive(CAN1, CAN_FIFO0, &message);// 接收消息 
	// 组装canopen数据包 
	Rx_Message.cob_id = message.StdId; // 功能码和节点ID 
	Rx_Message.rtr = (message.RTR == CAN_RTR_DATA) ? 0 : 1; // 标识符类型 
	Rx_Message.len = message.DLC; // 数据包长度 
	memcpy(Rx_Message.data, message.Data, message.DLC); // 数据 
	// canopen数据包分配处理函数 
	canDispatch(&TestSlave_Data, &Rx_Message);
}*/


uint8_t canSend(CAN_PORT notused, Message *message)
{
	uint32_t i = 0xFFFFFF;
	CanTxMsg TxMessage;
	uint8_t TransmitMailbox = 0;

	/* 组装CAN数据包 */
	TxMessage.DLC = message->len; /* 数据长度 */
	memcpy(TxMessage.Data, message->data, message->len); /* 数据 */
	TxMessage.IDE = CAN_ID_STD; /* 标准ID */
	TxMessage.StdId = message->cob_id; /* 标识符 */
	TxMessage.RTR = (message->rtr == CAN_RTR_DATA) ? 0 : 2; /* 数据帧 */

	/* 发送数据包 */
	TransmitMailbox = CAN_Transmit(CAN1, &TxMessage);
	/* 等待发送成功 */
	while((CAN_TransmitStatus(CAN1, TransmitMailbox) != CANTXOK) && --i);
	/* 成功0 超时1 */
	return (i != 0) ? 0 : 1;
}



/**************************END OF FILE************************************/





#include "mcu_uart_task.h"
#include "balance_test.h"


//说明，计算异或校验和，传入的结构体强转为(uint8_t *)类型，满足长度为4的倍数，且最后4字节分别是 uint8_t reserved_check[3] uint8_t check
//使用返回值赋值check
static uint8_t XOR_check_calculate(uint8_t* struct_ptr, uint32_t len)
{
    uint8_t *array = struct_ptr;
    uint8_t check = 0;
    for(int i = 2; i < len - 1; i ++)
    {
        check ^= array[i];
    }
    return check;
}



//*与上位机的相互通信--------------------------------------------------------------------------------------------
//主要使用无线串口


//debug  对应位置已经初始化，这里只显示接口
#define DEBUG_MCU_UART_INDEX            UART_1
#define DEBUG__UART_BAUDRATE            115200
#define DEBUG_MCU_UART_TX_PIN           UART1_TX_P04_1
#define DEBUG_MCU_UART_RX_PIN           UART1_RX_P04_0



UartCmd_Struct uart_cmd = {0}; //接收上位机命令结构体
UartCmd_Struct uart_cmd_buf = {0}; //接收上位机命令结构体缓冲

//基本变量
uint8_t  get_data_wl = 0;                 //数据接收变量，一次一字节 debug_uart和uart共用
uint8_t uart_get_data_wl[64];             //串口接收数据缓冲区， fifo挂载在这里
uint8_t fifo_get_data_wl[64];             //fifo输出读出缓冲区，
fifo_struct uart_data_fifo_wl;          //fifo配置结构体
uint32_t fifo_data_count_wl = 2;          //fifo 数据个数 用于一次性将fifo区数据发送 这里两字节两字节接收
uint32_t fifo_data_first_clean_wl = 1;



//无线串口初始化函数
void vPartTask_mcu_debug_uart_init(void)
{
    if(wireless_uart_init())                                                    // 判断是否通过初始化
    {
        while(1)                                                                // 初始化失败就在这进入死循环
        {
            gpio_toggle_level(P19_0);                                            // 翻转 LED 引脚输出电平 控制 LED 亮灭
            system_delay_ms(100);                                               // 短延时快速闪灯表示异常
        }
    }
    fifo_init(&uart_data_fifo_wl, FIFO_DATA_8BIT, uart_get_data_wl, 64);              // 初始化 fifo 挂载缓冲区
    //uart_init(DEBUG_MCU_UART_INDEX, DEBUG_UART_BAUDRATE, DEBUG_MCU_UART_TX_PIN, DEBUG_MCU_UART_RX_PIN);
    //? 逐飞已初始化该引脚

    //uart_rx_interrupt(DEBUG_MCU_UART_INDEX, 1);
    //? 逐飞已初始化该中断
    wireless_uart_send_string("esc_mcu_left\r\n");
}


//说明 数据解析函数
//想收到对应数据就改sizeof(uart_cmd_buf)  和对应的&uart_cmd_buf 用注释的回发进行检验
static void mcu_uart_get_data_wl(void)
{
    uint32_t read_len = sizeof(uart_cmd);
    if(fifo_used(&uart_data_fifo_wl) < 2)                                                // 读取到数据了
    {
        return;
    }
    uint8_t byte_start[2];      //0xAA起始 0x55第二 
    fifo_read_buffer(&uart_data_fifo_wl, &byte_start, &fifo_data_count_wl, FIFO_READ_ONLY);    // 将 fifo 第一字节数据读出并清空第一字节
    if(byte_start[0] != 0xAA || byte_start[1] != 0x55)
    {
        fifo_read_buffer(&uart_data_fifo_wl, &byte_start, &fifo_data_first_clean_wl, FIFO_READ_AND_CLEAN);
        return;
    }
    if(fifo_used(&uart_data_fifo_wl) >= read_len)                                                // 读取到数据了
    {
        fifo_read_buffer(&uart_data_fifo_wl, &uart_cmd_buf, &read_len, FIFO_READ_AND_CLEAN);
        if(uart_cmd_buf.check == XOR_check_calculate((uint8_t*)&uart_cmd_buf, sizeof(uart_cmd_buf)))
        {
            uart_cmd = uart_cmd_buf;
            wireless_uart_send_buffer((uint8_t*)&uart_cmd, sizeof(uart_cmd));   //回发确定发送正确
            //uart_write_buffer(DEBUG_ESC_MCU_UART_INDEX, (uint8_t*)&esc_rx_struct, sizeof(esc_rx_struct));回发测试
        }
    }
}


//发送数据初始化
static void mcu_tx_update_wl(void)
{
    uart_cmd.byte1 = 0xAA;
    uart_cmd.byte2 = 0x55;
    uart_cmd.check = XOR_check_calculate((uint8_t*)&uart_cmd, sizeof(uart_cmd));
}

void mcu_uart_send_data_wl(void)
{
    mcu_tx_update_wl();
    wireless_uart_send_buffer((uint8_t*)&uart_cmd, sizeof(uart_cmd));      // 将读取到的数据发送出去
}





















//*与电调mcu的相互通信--------------------------------------------------------------------------------------------



#define MCU_TO_ECU_BLDC1_UART_INDEX        UART_5
#define MCU_TO_ECU_BLDC1_UART_BAUDRATE     115200
#define MCU_TO_ECU_BLDC1_UART_TX_PIN       UART5_TX_P06_1
#define MCU_TO_ECU_BLDC1_UART_RX_PIN       UART5_RX_P06_0
//>pP06_1   p06_0后续自己配置 

#define MCU_TO_ECU_BLDC2_UART_INDEX        UART_4
#define MCU_TO_ECU_BLDC2_UART_BAUDRATE     115200
#define MCU_TO_ECU_BLDC2_UART_TX_PIN       UART4_TX_P14_1
#define MCU_TO_ECU_BLDC2_UART_RX_PIN       UART4_RX_P14_0



//基本变量
uint8  get_data = 0;                 //数据接收变量，一次一字节 debug_uart和uart共用
uint8 uart_get_data[64];             //串口接收数据缓冲区， fifo挂载在这里
uint8 fifo_get_data[64];             //fifo输出读出缓冲区，
fifo_struct uart_data_fifo;          //fifo配置结构体
uint32_t fifo_data_count = 2;          //fifo 数据个数 用于一次性将fifo区数据发送 这里两字节两字节接收
uint32_t fifo_data_first_clean = 1;



//自定义收发变量 备份一个作为缓冲
EscMcu_Rx esc_rx_struct;        //接收数据结构体
EscMcu_Rx esc_rx_struct_buf;    //用于检验异或校验

Mcu_Tx mcu_tx = {0};


//串口通信任务初始化
void vPartTask_mcu_to_escmcu_uart_init(void)
{
    fifo_init(&uart_data_fifo, FIFO_DATA_8BIT, uart_get_data, 64);              // 初始化 fifo 挂载缓冲区
    
    //uart_init(MCU_TO_ECU_BLDC1_UART_INDEX, MCU_TO_ECU_BLDC1_UART_BAUDRATE, MCU_TO_ECU_BLDC1_UART_TX_PIN, MCU_TO_ECU_BLDC1_UART_RX_PIN);
    uart_init(MCU_TO_ECU_BLDC2_UART_INDEX, MCU_TO_ECU_BLDC2_UART_BAUDRATE, MCU_TO_ECU_BLDC2_UART_TX_PIN, MCU_TO_ECU_BLDC2_UART_RX_PIN);

    

    uart_rx_interrupt(MCU_TO_ECU_BLDC1_UART_INDEX, 1);           //开启串口接收中断
    uart_rx_interrupt(MCU_TO_ECU_BLDC2_UART_INDEX, 1);           //开启串口接收中断
}



//发送数据初始化
static void mcu_tx_update(void)
{
    mcu_tx.byte1 = 0xAA;
    mcu_tx.byte2 = 0x55;

    mcu_tx.mcu_data.posture_angle.pitch = imu.pitch;
    mcu_tx.mcu_data.posture_angle.roll = imu.roll;
    mcu_tx.mcu_data.posture_angle.yaw = imu.yaw;

    mcu_tx.mcu_data.control.target_height = 0.15f;//测试用
    mcu_tx.mcu_data.control.target_speed_left = 1.57f;//测试用
    mcu_tx.mcu_data.control.target_speed_right = 1.57f;//测试用
    mcu_tx.mcu_data.control.target_gyro_z = 0.0f;//测试用        

    mcu_tx.check = XOR_check_calculate((uint8_t*)&mcu_tx, sizeof(mcu_tx));
}

//说明 数据发送函数
//用法 调试阶段一般在主函数周期调用 使用阶段可使用按钮进行外部中断调用
void mcu_to_ecu_uart_send_data(void)
{
    mcu_tx_update();
    uart_write_buffer(MCU_TO_ECU_BLDC1_UART_INDEX, (uint8_t*)&mcu_tx, sizeof(Mcu_Tx));      // 将读取到的数据发送出去
    uart_write_buffer(MCU_TO_ECU_BLDC2_UART_INDEX, (uint8_t*)&mcu_tx, sizeof(Mcu_Tx));      // 将读取到的数据发送出去
}




//说明 数据解析函数
//想收到对应数据就改sizeof(esc_rx_struct_buf)  和对应的&esc_rx_struct_buf 用注释的回发进行检验
static void mcu_uart_get_data(void)
{
    uint32_t read_len = sizeof(esc_rx_struct_buf);
    if(fifo_used(&uart_data_fifo) < 2)                                                // 读取到数据了
    {
        return;
    }
    uint8_t byte_start[2];      //0xAA起始 0x55第二 
    fifo_read_buffer(&uart_data_fifo, &byte_start, &fifo_data_count, FIFO_READ_ONLY);    // 将 fifo 第一字节数据读出并清空第一字节
    if(byte_start[0] != 0xAA || byte_start[1] != 0x55)
    {
        fifo_read_buffer(&uart_data_fifo, &byte_start, &fifo_data_first_clean, FIFO_READ_AND_CLEAN);
        return;
    }
    if(fifo_used(&uart_data_fifo) >= read_len)                                                // 读取到数据了
    {
        fifo_read_buffer(&uart_data_fifo, &esc_rx_struct_buf, &read_len, FIFO_READ_AND_CLEAN);
        if(esc_rx_struct_buf.check == XOR_check_calculate((uint8_t*)&esc_rx_struct_buf, sizeof(esc_rx_struct_buf)))
        {
            esc_rx_struct = esc_rx_struct_buf;
            //uart_write_buffer(DEBUG_ESC_MCU_UART_INDEX, (uint8_t*)&esc_rx_struct, sizeof(esc_rx_struct));
        }
    }
}

























/*
* 接收端使用：
1.esc_uart_init(){fifo_init uart_init uart_rx_interrupt}
2.定义自己的uart_rx_interrupt_handler()在isr中调用 (uart_rx_interrupt_handler()中放入解析函数 esc_uart_get_data())
3.根据发送端调整解析函数的 //!解析数组
? 我们这里收发数据的核心是   通过帧头AA 55判断包开头按长度存入buf,进行异或校验,校验通过存入接收数据结构体
? 为了方便，这里保留帧头帧尾校验位



* 发送端使用：
1.定义 初始化+校验位更新函数esc_mcu_tx_update()   这里为了避免忘记初始化，采用每次更新都赋值帧头，后续可去除
2.esc_uart_send_data()  其中调用esc_mcu_tx_update() uart_write_buffer() //! 这里可调整发送数组
*/





//zf电调修改
//上位机
//>已实现无线串口接收上位机数据，存在debug_struct中
//debug基本变量
uint8  get_data_debug = 0;                 //数据接收变量，一次一字节 debug_uart和uart共用
uint8 uart_get_data_debug[64];             //串口接收数据缓冲区， fifo挂载在这里
uint8 fifo_get_data_debug[64];             //fifo输出读出缓冲区，
fifo_struct uart_data_fifo_debug;          //fifo配置结构体


Debug_Struct debug_struct = {0};            //无线串口接收修改结构体
char esc_uart_debug_buffer[64];

void vPartTask_mcu_debug_init(void)
{
    #if WIRELESS_NODE
    if(wireless_uart_init())                                                    // 判断是否通过初始化
    {
        while(1)                                                                // 初始化失败就在这进入死循环
        {
            gpio_toggle_level(P19_0);                                            // 翻转 LED 引脚输出电平 控制 LED 亮灭
            system_delay_ms(100);                                               // 短延时快速闪灯表示异常
        }
    }
    fifo_init(&uart_data_fifo_wl, FIFO_DATA_8BIT, uart_get_data_wl, 64);              // 初始化 fifo 挂载缓冲区
    //uart_init(DEBUG_MCU_UART_INDEX, DEBUG_UART_BAUDRATE, DEBUG_MCU_UART_TX_PIN, DEBUG_MCU_UART_RX_PIN);
    //? 逐飞已初始化该引脚

    //uart_rx_interrupt(DEBUG_MCU_UART_INDEX, 1);
    //? 逐飞已初始化该中断
    wireless_uart_send_string("esc_mcu_left\r\n");

    #else

    uart_receiver_init();


    #endif
}
static void uart_get_data_string(void)//字符串解析
{
    uint32_t read_len = sizeof(esc_uart_debug_buffer);
    fifo_read_buffer(&uart_data_fifo_wl, esc_uart_debug_buffer, &read_len, FIFO_READ_AND_CLEAN);
    if(esc_uart_debug_buffer[0] == 'S' && esc_uart_debug_buffer[1] == 'T' && esc_uart_debug_buffer[2] == 'R' && esc_uart_debug_buffer[3] == 'I' && esc_uart_debug_buffer[4] == 'N' && esc_uart_debug_buffer[5] == 'G')
    {
        sscanf(esc_uart_debug_buffer, "STRING,%f,%f,%f", &debug_struct.target_speed,
        &debug_struct.target_gyro_z, &debug_struct.target_height);
        wireless_uart_send_buffer((uint8_t*)&esc_uart_debug_buffer, sizeof(esc_uart_debug_buffer));//回发测试
    }

    else if(esc_uart_debug_buffer[0] == 'P' && esc_uart_debug_buffer[1] == 'I' && esc_uart_debug_buffer[2] == 'D' && esc_uart_debug_buffer[3] == 'W' && esc_uart_debug_buffer[4] == 'H' && esc_uart_debug_buffer[5] == 'L')
    {
        sscanf(esc_uart_debug_buffer, "PIDWHL,%f,%f,%f,%f,%hd,%f,%f,%f", &debug_struct_pid.K_pitch, &debug_struct_pid.K_speed, 
            &debug_struct_pid.K_pitch_gyro, &debug_struct_pid.zero_pitch, &debug_struct_pid.zero_duty, &debug_struct_pid.K_turn, &debug_struct_pid.K_posture, &debug_struct_pid.bias_value);
        wireless_uart_send_buffer((uint8_t*)&esc_uart_debug_buffer, sizeof(esc_uart_debug_buffer));//回发测试

    }
    else if(esc_uart_debug_buffer[0] == 'T' && esc_uart_debug_buffer[1] == 'A' && esc_uart_debug_buffer[2] == 'R' && esc_uart_debug_buffer[3] == 'G' && esc_uart_debug_buffer[4] == 'E' && esc_uart_debug_buffer[5] == 'T')
    {
        float target_coordinate_x_temp = 0.0f;
        float target_coordinate_y_temp = 0.0f;
        int target_coordinate_index_temp = 0;
        int target_coordinate_num = 0;

        sscanf(esc_uart_debug_buffer, "TARGET,%f,%f,%d,%d", &target_coordinate_x_temp, &target_coordinate_y_temp, &target_coordinate_index_temp, &target_coordinate_num);
        if(target_coordinate_index_temp <= 255 && target_coordinate_index_temp >= 0)
        {
            coordinate.target_coordinate_state.target_coordinate_x[target_coordinate_index_temp] = target_coordinate_x_temp;
            coordinate.target_coordinate_state.target_coordinate_y[target_coordinate_index_temp] = target_coordinate_y_temp;
            coordinate.target_coordinate_state.target_coordinate_num = target_coordinate_num;
        }

        wireless_uart_send_buffer((uint8_t*)&esc_uart_debug_buffer, sizeof(esc_uart_debug_buffer));//回发测试
        flag_get = 0;
    }


    //遥控器部分
    


}


//电调
/*
static void uart_get_data_string(void)//字符串解析
{
    uint32_t read_len = sizeof(esc_uart_debug_buffer);
    fifo_read_buffer(&uart_data_fifo_wl, esc_uart_debug_buffer, &read_len, FIFO_READ_AND_CLEAN);
    if(esc_uart_debug_buffer[0] == 'S' && esc_uart_debug_buffer[1] == 'T' && esc_uart_debug_buffer[2] == 'R' && esc_uart_debug_buffer[3] == 'I' && esc_uart_debug_buffer[4] == 'N' && esc_uart_debug_buffer[5] == 'G')
    {
        sscanf(esc_uart_debug_buffer, "STRING,%f,%f,%f", &debug_struct.target_speed,
        &debug_struct.target_gyro_z, &debug_struct.target_height);

        //esc_rx_struct.mcu_data.posture_angle.pitch = atof(&esc_uart_debug_buffer[divide_position[2] + 1]);      
        //esc_rx_struct.mcu_data.posture_angle.roll = atof(&esc_uart_debug_buffer[divide_position[3] + 1]);
        //esc_rx_struct.mcu_data.posture_angle.yaw = atof(&esc_uart_debug_buffer[divide_position[4] + 1]); 
               
        wireless_uart_send_buffer((uint8_t*)&esc_uart_debug_buffer, sizeof(esc_uart_debug_buffer));//回发测试
    }

}

*/
#include "small_driver_uart_control.h"

void small_driver_uart_init_self(void)
{
    uart_init(UART_4, 460800, UART4_TX_P14_1, UART4_RX_P14_0);      // 串口初始化

    uart_rx_interrupt(UART_4, 1);                                                    // 使能串口接收中断

    small_driver_init();                                                                        // 结构体参数初始化

    small_driver_set_duty(0, 0);                                                                // 设置0占空比


    small_driver_get_voltage();
    small_driver_get_speed();                                                                   // 获取实时速度数据

}











#include "zf_device_uart_receiver.h"
//说明 接收中断
//使用 无线串口
//! 内含数据解析函数
void uart_rx_interrupt_handler (void)   //声明在isr.c, 在uart6 和uart2中触发
{
    #if WIRELESS_NODE == 1
    if(uart_query_byte(DEBUG_MCU_UART_INDEX, &get_data_wl))                                  // 接收数据 查询式 有数据会返回 TRUE 没有数据会返回 FALSE
    {
        fifo_write_buffer(&uart_data_fifo_wl, &get_data_wl, 1);                                       // 将数据写入 fifo 中
        if(get_data_wl == '\n')                                                                 // 如果接收数据是换行符 代表一帧数据结束了
        {
            uart_get_data_string();                                                                 // 进行字符串解析
        }


    }
    #else
    
    uart_receiver_callback();


    #endif
}

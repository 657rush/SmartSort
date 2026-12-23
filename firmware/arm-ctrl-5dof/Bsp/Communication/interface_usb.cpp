/**
 * @file interface_usb.cpp
 * @brief USB通信接口实现 - USB CDC虚拟串口收发、多端点支持
 *
 * 支持两个USB端点对：
 *   - CDC端点（CDC_OUT_EP/CDC_IN_EP）：用于ASCII协议通信
 *   - ODrive端点（ODRIVE_OUT_EP/ODRIVE_IN_EP）：用于原生二进制协议
 *
 * 数据流架构：
 *   USB接收 -> usb_rx_process_packet() -> UsbServerTask线程 -> ASCII_protocol_parse_stream() / usb_channel.process_packet()
 *   发送数据 -> USBSender::process_packet() -> CDC_Transmit_FS()
 */

//#include "common_inc.h"
#include "ascii_processor.hpp"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "interface_usb.hpp"
#include "freertos_inc.h"

/** @brief USB服务任务句柄 */
osThreadId_t usbServerTaskHandle;

/** @brief USB通信统计信息 */
USBStats_t usb_stats_ = {0};

/**
 * @brief USB数据包发送器
 *
 * 将数据包通过USB CDC端点发送出去。
 * 使用信号量同步，确保不会同时发送多个数据包导致冲突。
 */
class USBSender : public PacketSink
{
public:
    /**
     * @brief 构造函数
     * @param endpoint_pair USB端点对编号
     * @param sem_usb_tx 发送完成信号量引用
     */
    USBSender(uint8_t endpoint_pair, const osSemaphoreId &sem_usb_tx)
        : endpoint_pair_(endpoint_pair), sem_usb_tx_(sem_usb_tx)
    {}

    /**
     * @brief 发送一个数据包
     * @param buffer 数据缓冲区
     * @param length 数据长度
     * @return 0表示成功，-1表示失败
     */
    int process_packet(const uint8_t *buffer, size_t length) override
    {
        // 不能发送部分数据包
        if (length > USB_TX_DATA_SIZE)
            return -1;
        // 等待USB接口就绪
        if (osSemaphoreAcquire(sem_usb_tx_, PROTOCOL_SERVER_TIMEOUT_MS) != osOK)
        {
            // 如果主机重置设备，TX完成回调可能永远不会被调用，
            // sem_usb_tx_信号量也永远不会被释放。
            // 处理方法：超时后直接覆盖TX缓冲区（意味着通道不再是无损的）。
            // TODO: 正确实现端点重置处理
            usb_stats_.tx_overrun_cnt++;
        }

        // 发送数据包
        uint8_t status = CDC_Transmit_FS_WithEndpoint(const_cast<uint8_t *>(buffer), length, endpoint_pair_);
        if (status != USBD_OK)
        {
            osSemaphoreRelease(sem_usb_tx_);
            return -1;
        }
        usb_stats_.tx_cnt++;

        return 0;
    }

private:
    uint8_t endpoint_pair_;              /**< USB端点对编号 */
    const osSemaphoreId &sem_usb_tx_;    /**< 发送完成信号量引用 */
};

// 注意：这里使用了相同的信号量，因此两个端点不能同时发送
// 如果需要并发发送，可以使用独立的信号量

/** @brief CDC端点数据包发送器（用于ASCII协议通信） */
USBSender usb_packet_output_cdc(CDC_OUT_EP, sem_usb_tx);

/** @brief ODrive端点数据包发送器（用于原生二进制协议通信） */
USBSender usb_packet_output_native(ODRIVE_OUT_EP, sem_usb_tx);

/**
 * @brief 将PacketSink包装为StreamSink适配器
 *
 * 将数据包级别的发送接口适配为流级别的发送接口，
 * 自动将大数据流拆分为多个USB数据包发送。
 */
class TreatPacketSinkAsStreamSink : public StreamSink
{
public:
    TreatPacketSinkAsStreamSink(PacketSink &output) : output_(output)
    {
        channelType = CHANNEL_TYPE_USB;
    }

    /**
     * @brief 发送字节流
     *
     * 循环发送直到所有字节都发送完毕，每次发送一个USB数据包大小的数据块。
     */
    int process_bytes(const uint8_t *buffer, size_t length, size_t *processed_bytes)
    {
        while (length)
        {
            size_t chunk = length < USB_TX_DATA_SIZE ? length : USB_TX_DATA_SIZE;
            if (output_.process_packet(buffer, length) != 0)
                return -1;
            buffer += chunk;
            length -= chunk;
            if (processed_bytes)
                *processed_bytes += chunk;
        }
        return 0;
    }

    size_t get_free_space()
    { return SIZE_MAX; }

private:
    PacketSink &output_;    /**< 底层数据包发送器引用 */
} usb_stream_output(usb_packet_output_cdc);

// 此指针供printf功能使用，extern声明在头文件中
// TODO: 减少这种全局指针的耦合
StreamSink *usbStreamOutputPtr = &usb_stream_output;

/** @brief 原生协议双向数据包通道 */
BidirectionalPacketBasedChannel usb_channel(usb_packet_output_native);


/**
 * @brief USB接口描述结构体
 *
 * 用于描述一个USB端点的状态信息，包括接收缓冲区和数据待处理标志。
 */
struct USBInterface
{
    uint8_t *rx_buf = nullptr;      /**< 接收数据缓冲区指针 */
    uint32_t rx_len = 0;            /**< 接收数据长度 */
    bool data_pending = false;      /**< 是否有待处理数据 */
    uint8_t out_ep;                 /**< 输出端点号 */
    uint8_t in_ep;                  /**< 输入端点号 */
    USBSender &usb_sender;          /**< 关联的USB发送器 */
};

// 注意：使用静态变量降低了模块化程度
// 注意：使用单个接收信号量并轮询data_pending标志，允许单一线程处理所有端点

/** @brief CDC接口实例 */
static USBInterface CDC_interface = {
    .rx_buf = nullptr,
    .rx_len = 0,
    .data_pending = false,
    .out_ep = CDC_OUT_EP,
    .in_ep = CDC_IN_EP,
    .usb_sender = usb_packet_output_cdc,
};

/** @brief ODrive原生协议接口实例 */
static USBInterface ODrive_interface = {
    .rx_buf = nullptr,
    .rx_len = 0,
    .data_pending = false,
    .out_ep = ODRIVE_OUT_EP,
    .in_ep = ODRIVE_IN_EP,
    .usb_sender = usb_packet_output_native,
};

/**
 * @brief USB服务任务主函数
 *
 * 无限循环等待USB接收信号量，当有数据到达时：
 *   - CDC接口数据：通过ASCII协议解析器处理
 *   - ODrive接口数据：通过原生协议通道处理
 *
 * @param ctx 线程上下文（未使用）
 */
static void UsbServerTask(void *ctx)
{
    (void) ctx;

    for (;;)
    {
        osStatus sem_stat = osSemaphoreAcquire(sem_usb_rx, osWaitForever);
        if (sem_stat == osOK)
        {
            usb_stats_.rx_cnt++;

            // 处理CDC接口数据（ASCII协议）
            if (CDC_interface.data_pending)
            {
                CDC_interface.data_pending = false;

                ASCII_protocol_parse_stream(CDC_interface.rx_buf, CDC_interface.rx_len, usb_stream_output);
                USBD_CDC_ReceivePacket_WithEndpoint(&hUsbDeviceFS, CDC_interface.out_ep);  // 允许接收下一个数据包
            }

            // 处理ODrive接口数据（原生协议）
            if (ODrive_interface.data_pending)
            {
                ODrive_interface.data_pending = false;
                usb_channel.process_packet(ODrive_interface.rx_buf, ODrive_interface.rx_len);
                USBD_CDC_ReceivePacket_WithEndpoint(&hUsbDeviceFS, ODrive_interface.out_ep);  // 允许接收下一个数据包
            }
        }
    }
}

/**
 * @brief USB接收数据包处理（由CDC_Receive_FS回调调用）
 *
 * 将接收到的数据包信息存储到对应的USBInterface中，
 * 并通过释放信号量通知USB服务任务进行处理。
 *
 * 注意：在上一个数据包处理完成之前，不会允许下一个USB数据包到达，
 * 因此可以直接写入这些变量，无需担心竞态条件。
 *
 * @param buf 接收数据缓冲区
 * @param len 数据长度
 * @param endpoint_pair 端点对编号
 */
void usb_rx_process_packet(uint8_t *buf, uint32_t len, uint8_t endpoint_pair)
{
    USBInterface *usb_iface;
    if (endpoint_pair == CDC_interface.out_ep)
    {
        usb_iface = &CDC_interface;
    } else if (endpoint_pair == ODrive_interface.out_ep)
    {
        usb_iface = &ODrive_interface;
    } else
    {
        return;
    }

    // 在上一个数据包处理完成之前，不会允许下一个USB数据包到达，
    // 因此可以直接写入这些变量，无需担心竞态条件
    usb_iface->rx_buf = buf;
    usb_iface->rx_len = len;
    usb_iface->data_pending = true;
    osSemaphoreRelease(sem_usb_rx);
}

/** @brief USB服务任务属性配置 */
const osThreadAttr_t usbServerTask_attributes = {
    .name = "UsbServerTask",
    .stack_size = 2000,
    .priority = (osPriority_t) osPriorityNormal,
};

/**
 * @brief 启动USB通信服务
 *
 * 创建USB通信线程，开始处理USB数据的收发。
 */
void StartUsbServer()
{
    usbServerTaskHandle = osThreadNew(UsbServerTask, nullptr, &usbServerTask_attributes);
}

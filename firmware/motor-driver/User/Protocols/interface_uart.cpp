#include "interface_uart.h"
#include "configurations.h"
#include "motor.h"
#include "motor_constants.h"
#include "usart.h"
#include "float_utils.h"
#include "can.h"
#include <stdlib.h>   // atoi, atof

/*===========================================================================
 * CAN 桥接命令 -- 通过串口转发控制指令到 CAN 总线上的其他电机
 *---------------------------------------------------------------------------
 * 命令格式: @ <node_id> <cmd_abbr> [arg1] [arg2]
 *   例: @ 1 POS 3.5       → 节点1, 位置环, 目标3.5圈
 *   例: @ 2 VEL 10.0      → 节点2, 速度环, 目标10 rps
 *   例: @ 1 POST 5.0 2.0  → 节点1, 位置+时间, 5.0圈 2.0秒
 *   例: @ 3 CUR 1.5       → 节点3, 电流环, 目标1.5A
 *   例: @ 2 CAL           → 节点2, 触发校准
 *===========================================================================*/

/* --- 参数类型枚举 --- */
typedef enum {
    ATYPE_NONE   = 0,  // 无参数 (如 CAL, HOME, 查询命令)
    ATYPE_FLOAT  = 1,  // 1个 float 参数 (如 CUR, VEL, POS)
    ATYPE_FLOAT2 = 2,  // 2个 float 参数 (如 POST, POSV)
    ATYPE_UINT32 = 3,  // 1个 uint32 参数 (如 EN, NID, AUTOEN, STALL)
    ATYPE_INT32  = 4,  // 1个 int32 参数 (如 KP, KV, KI, KD)
} CanArgType;

/* --- 命令缩写映射表项 --- */
typedef struct {
    const char* name;     // 命令缩写 (大写, 2~6字符)
    uint8_t     cmd;      // CAN 命令码
    uint8_t     dataLen;  // CAN 数据长度
    CanArgType  argType;  // 参数类型
    uint8_t     hasSave;  // 是否支持 EEPROM 保存 (config命令)
} CanCmdEntry;

/* --- 命令缩写 → CAN 命令码映射表 --- */
static const CanCmdEntry canCmdTable[] = {
    //===== 电机控制 (0x01~0x07) =====
    {"EN",     0x01, 4, ATYPE_UINT32, 0},  // 使能电机: 1=使能, 0=停止
    {"CAL",    0x02, 0, ATYPE_NONE,   0},  // 触发编码器校准
    {"CUR",    0x03, 4, ATYPE_FLOAT,  0},  // 电流环 (A)
    {"VEL",    0x04, 4, ATYPE_FLOAT,  0},  // 速度环 (rps)
    {"POS",    0x05, 5, ATYPE_FLOAT,  0},  // 位置环 (圈), 第5字节为响应标志
    {"POST",   0x06, 8, ATYPE_FLOAT2, 0},  // 位置+时间 (圈, 秒)
    {"POSV",   0x07, 8, ATYPE_FLOAT2, 0},  // 位置+限速 (圈, rps)

    //===== EEPROM 配置 (0x11~0x1B) =====
    {"NID",    0x11, 5, ATYPE_UINT32, 1},  // 设置节点ID
    {"CLIM",   0x12, 5, ATYPE_FLOAT,  1},  // 电流限制 (A)
    {"VLIM",   0x13, 5, ATYPE_FLOAT,  1},  // 速度限制 (rps)
    {"ACC",    0x14, 5, ATYPE_FLOAT,  1},  // 加速度 (rps/s)
    {"HOME",   0x15, 0, ATYPE_NONE,   1},  // 设当前为零点
    {"AUTOEN", 0x16, 5, ATYPE_UINT32, 1},  // 上电自动使能: 1=开, 0=关
    {"KP",     0x17, 5, ATYPE_INT32,  1},  // DCE 比例系数
    {"KV",     0x18, 5, ATYPE_INT32,  1},  // DCE 速度系数
    {"KI",     0x19, 5, ATYPE_INT32,  1},  // DCE 积分系数
    {"KD",     0x1A, 5, ATYPE_INT32,  1},  // DCE 微分系数
    {"STALL",  0x1B, 5, ATYPE_UINT32, 1},  // 堵转保护: 1=开, 0=关

    //===== 状态查询 (0x21~0x24) =====
    {"GCUR",   0x21, 0, ATYPE_NONE,   0},  // 查询电流
    {"GVEL",   0x22, 0, ATYPE_NONE,   0},  // 查询速度
    {"GPOS",   0x23, 0, ATYPE_NONE,   0},  // 查询位置
    {"GOFF",   0x24, 0, ATYPE_NONE,   0},  // 查询零点偏移

    //===== 系统命令 (0x7E~0x7F) =====
    {"ERASE",  0x7E, 0, ATYPE_NONE,   0},  // 恢复出厂设置
    {"REBOOT", 0x7F, 0, ATYPE_NONE,   0},  // 软件重启
};
#define CAN_CMD_TABLE_SIZE (sizeof(canCmdTable) / sizeof(CanCmdEntry))

/*===========================================================================
 * 辅助函数: 浮点数 ↔ 小端字节序
 *===========================================================================*/

/** @brief 将 float 值打包为4字节小端序写入 buf */
static void packFloat(uint8_t* buf, float val) {
    uint8_t* p = (uint8_t*)&val;
    for (int i = 0; i < 4; i++) buf[i] = p[i];
}

/** @brief 将 uint32 值打包为4字节小端序写入 buf */
static void packUint32(uint8_t* buf, uint32_t val) {
    buf[0] = (uint8_t)(val);
    buf[1] = (uint8_t)(val >> 8);
    buf[2] = (uint8_t)(val >> 16);
    buf[3] = (uint8_t)(val >> 24);
}

/** @brief 将 int32 值打包为4字节小端序写入 buf */
static void packInt32(uint8_t* buf, int32_t val) {
    packUint32(buf, (uint32_t)val);
}

/*===========================================================================
 * CAN 桥接命令发送
 *===========================================================================*/

/**
 * @brief 查找命令缩写对应的映射表项
 * @param name 命令缩写 (如 "POS", "VEL")
 * @return 找到返回表项指针，否则返回 NULL
 */
static const CanCmdEntry* findCanCmd(const char* name) {
    for (int i = 0; i < (int)CAN_CMD_TABLE_SIZE; i++) {
        // 大小写不敏感比较
        const char* a = canCmdTable[i].name;
        const char* b = name;
        while (*a && *b) {
            char ca = *a;
            char cb = *b;
            if (cb >= 'a' && cb <= 'z') cb -= 32;  // 小写转大写
            if (ca != cb) break;
            a++; b++;
        }
        if (*a == '\0' && *b == '\0') {
            return &canCmdTable[i];
        }
    }
    return NULL;
}

/**
 * @brief 打印 CAN 桥接命令帮助信息
 */
static void printCanBridgeHelp(void) {
    printf("[CAN-Bridge] 可用命令: EN CAL CUR VEL POS POST POSV | "
           "NID CLIM VLIM ACC HOME AUTOEN KP KV KI KD STALL | "
           "GCUR GVEL GPOS GOFF | ERASE REBOOT\r\n");
}

/**
 * @brief 处理 CAN 桥接命令
 * @param cmdStr 命令字符串 (如 "@ 1 POS 3.5")
 * @note 解析 → 查找命令 → 打包数据 → CAN_Send
 */
static void doCanBridgeCommand(const char* cmdStr) {
    int   nodeId   = 0;
    char  abbr[8]  = {0};
    float arg1     = 0;
    float arg2     = 0;
    int   argCount = 0;

    // ---- 手动解析: @ <node_id> <cmd_abbr> [arg1] [arg2] ----
    // 注: 不用 sscanf，因为 newlib-nano 中 sscanf 不支持 %f 浮点解析
    const char* p = cmdStr;

    // 跳过 '@'
    if (*p == '@') p++;

    // 跳过空白
    while (*p == ' ' || *p == '\t') p++;

    // 解析 node_id (十进制整数)
    if (*p < '0' || *p > '9') {
        printf("[CAN-Bridge] 格式错误。用法: @ <节点ID> <命令> [参数...]\r\n");
        printCanBridgeHelp();
        return;
    }
    nodeId = atoi(p);
    while (*p >= '0' && *p <= '9') p++;   // 跳过数字

    // 跳过空白 → 命令缩写
    while (*p == ' ' || *p == '\t') p++;
    int i = 0;
    while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n' && i < 7) {
        abbr[i++] = *p++;
    }
    abbr[i] = '\0';

    if (abbr[0] == '\0') {
        printf("[CAN-Bridge] 格式错误。用法: @ <节点ID> <命令> [参数...]\r\n");
        printCanBridgeHelp();
        return;
    }

    // ---- 查找命令缩写 ----
    const CanCmdEntry* entry = findCanCmd(abbr);
    if (!entry) {
        printf("[CAN-Bridge] 未知命令: '%s'\r\n", abbr);
        printCanBridgeHelp();
        return;
    }

    // ---- 解析参数 (atof 支持浮点) ----
    while (*p == ' ' || *p == '\t') p++;  // 跳过空白
    if (*p && *p != '\r' && *p != '\n') {
        arg1 = (float)atof(p);
        argCount = 1;
        // 跳过当前数字
        while (*p && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') p++;
        // 尝试解析第二个参数
        while (*p == ' ' || *p == '\t') p++;
        if (*p && *p != '\r' && *p != '\n') {
            arg2 = (float)atof(p);
            argCount = 2;
        }
    }

    // ---- 校验参数数量 ----
    int expected = 0;
    switch (entry->argType) {
        case ATYPE_FLOAT:  case ATYPE_UINT32: case ATYPE_INT32:  expected = 1; break;
        case ATYPE_FLOAT2:                                        expected = 2; break;
        default:                                                  expected = 0; break;
    }
    if (argCount < expected) {
        printf("[CAN-Bridge] '%s' 需要 %d 个参数, 但只给了 %d 个\r\n", abbr, expected, argCount);
        printCanBridgeHelp();
        return;
    }

    // ---- 打包数据 ----
    uint8_t data[8] = {0};
    switch (entry->argType) {
        case ATYPE_FLOAT:
            packFloat(data, arg1);
            break;
        case ATYPE_FLOAT2:
            packFloat(data, arg1);
            packFloat(data + 4, arg2);
            break;
        case ATYPE_UINT32:
            packUint32(data, (uint32_t)arg1);
            break;
        case ATYPE_INT32:
            packInt32(data, (int32_t)arg1);
            break;
        default:
            break;
    }

    // 对于 POS 命令 (0x05), 第5字节 = 是否需要响应 (默认0=不需要)
    // 对于 config 命令 (hasSave=1), 第5字节 = 是否写入EEPROM (默认0=不写)

    // ---- 发送 CAN 帧 (使用局部帧头，检查有界阻塞发送结果) ----
    CAN_TxHeaderTypeDef hdr = {
        .StdId = (((uint32_t)nodeId & 0x0FU) << 7U) | (entry->cmd & 0x7FU),
        .ExtId = 0x00U,
        .IDE = CAN_ID_STD,
        .RTR = CAN_RTR_DATA,
        .DLC = entry->dataLen,
        .TransmitGlobalTime = DISABLE
    };

    printf("[CAN-Bridge] → 节点%02d | %s(0x%02X) | data[%d]: ",
           nodeId, entry->name, entry->cmd, entry->dataLen);
    for (int i = 0; i < entry->dataLen && i < 8; i++) {
        printf("%02X ", data[i]);
    }
    // 打印浮点值方便确认 (用 printFloat 而非 printf %f，避免 newlib-nano 不支持)
    switch (entry->argType) {
        case ATYPE_FLOAT:
            printf("| float=");
            printFloat(*(float*)data);
            break;
        case ATYPE_FLOAT2:
            printf("| float1=");
            printFloat(*(float*)data);
            printf(" float2=");
            printFloat(*(float*)(data+4));
            break;
        case ATYPE_UINT32:
            printf("| uint32=%lu", *(uint32_t*)data);
            break;
        case ATYPE_INT32:
            printf("| int32=%ld", *(int32_t*)data);
            break;
        default:
            break;
    }
    printf("\r\n");

    CanSendStatus_t txStatus = CAN_SendBlocking(&hdr, data, 5U);
    if (txStatus == CAN_SEND_OK)
        printf("[CAN-Bridge] enqueued ok\r\n");
    else if (txStatus == CAN_SEND_FULL)
        printf("[CAN-Bridge] TX FAILED: mailbox full timeout\r\n");
    else
        printf("[CAN-Bridge] TX FAILED: HAL error\r\n");
}

// 独立的环形缓冲区 - 用于存储接收到的串口数据
uint8_t ring_buffer[BUFFER_SIZE];

// 命令缓冲区 - 用于存放解析前的命令数据
uint8_t command[BUFFER_SIZE];

// 环形缓冲区索引
uint8_t readIndex = 0;
uint8_t writeIndex = 0;

extern Motor motor;

/**
* @brief 增加读索引
* @param length 要增加的长度
*/
void UartAddReadIndex(uint8_t length) {
    readIndex += length;
    readIndex %= BUFFER_SIZE;
}

/**
* @brief 读取第i位数据 超过缓存区长度自动循环
* @param i 要读取的数据索引
*/

uint8_t UartRead(uint8_t i) {
    uint8_t index = i % BUFFER_SIZE;
    return ring_buffer[index];
}

/**
* @brief 计算未处理的数据长度
* @return 未处理的数据长度
* @retval 0 缓冲区为空
* @retval 1~BUFFER_SIZE-1 未处理的数据长度
* @retval BUFFER_SIZE 缓冲区已满
*/
uint8_t UartGetLength() {
    return (writeIndex + BUFFER_SIZE - readIndex) % BUFFER_SIZE;
}


/**
* @brief 计算缓冲区剩余空间
* @return 剩余空间
* @retval 0 缓冲区已满
* @retval 1~BUFFER_SIZE-1 剩余空间
* @retval BUFFER_SIZE 缓冲区为空
*/
uint8_t UartGetRemain() {
    return BUFFER_SIZE - UartGetLength();
}

/**
* @brief 向缓冲区写入数据
* @param data 要写入的数据指针
* @param length 要写入的数据长度
* @return 写入的数据长度
*/
uint8_t UartWriteData(uint8_t *data, uint8_t length) {
    // 如果缓冲区不足 则不写入数据 返回0
    if (UartGetRemain() < length) {
        return 0;
    }
    // 使用memcpy函数将数据写入环形缓冲区
    if (writeIndex + length < BUFFER_SIZE) {
        memcpy(ring_buffer + writeIndex, data, length);
        writeIndex += length;
    } else {
        uint8_t firstLength = BUFFER_SIZE - writeIndex;
        memcpy(ring_buffer + writeIndex, data, firstLength);
        memcpy(ring_buffer, data + firstLength, length - firstLength);
        writeIndex = length - firstLength;
    }
    return length;
}

/**
* @brief 尝试获取一条指令
* @param command 指令存放指针
* @return 获取的指令长度
* @retval 0 没有获取到指令
*/
uint8_t UartReceiveCommand() {
    float cur, pos, vel;
    int ret = 0;

    // 如果缓冲区长度小于COMMAND_MIN_LENGTH 则不可能有完整的指令
    if (UartGetLength() < COMMAND_MIN_LENGTH) {
        return 0;
    }

    // 按行消费：如果缓冲中存在 \r/\n 则只取第一行并跳过成对换行，避免吞掉后续命令
    uint8_t avail = UartGetLength();
    uint8_t lineLen = avail;
    uint8_t consumeLen = avail;
    for (uint8_t i = 0; i < avail; i++)
    {
        uint8_t ch = UartRead(readIndex + i);
        if (ch == '\r' || ch == '\n')
        {
            lineLen = i;
            consumeLen = i + 1U;
            if ((consumeLen < avail))
            {
                uint8_t next = UartRead(readIndex + consumeLen);
                if ((ch == '\r' && next == '\n') || (ch == '\n' && next == '\r'))
                    consumeLen++;
            }
            break;
        }
    }

    if (lineLen == 0U)
    {
        UartAddReadIndex(consumeLen);
        return 0;
    }

    memset(command, 0, sizeof(command));
    for (uint8_t i = 0; i < lineLen; i++) {
        command[i] = UartRead(readIndex + i);
    }
    uint8_t length = lineLen;

    // ===== 日志: 打印接收到的原始数据 =====
    printf("[UART RX] Received %d bytes: ", length);
    for (uint8_t i = 0; i < length; i++) {
        printf("%02X ", command[i]);
    }
    printf("| ASCII: ");
    for (uint8_t i = 0; i < length; i++) {
        if (command[i] >= 0x20 && command[i] <= 0x7E) {
            printf("%c", command[i]);
        } else {
            printf(".");
        }
    }
    printf("\r\n");

    // ===== 调试: 打印 command 数组内容 =====
    printf("[DEBUG] command[0] = 0x%02X ('%c'), command[1] = 0x%02X ('%c')\r\n",
           command[0], (command[0] >= 0x20 && command[0] <= 0x7E) ? command[0] : '.',
           command[1], (command[1] >= 0x20 && command[1] <= 0x7E) ? command[1] : '.');

    switch (command[0]) {
            case 'c':
                cur = parseNumber((char*)command);
                printf("[info] Set current to ");
                printFloat(cur);
                printf(" A.\r\n");
                if(motor.modeRunning != MODE_COMMAND_CURRENT)
                    motor.SetCtrlMode(MODE_COMMAND_CURRENT);
                motor.SetCurrentSetPoint((int32_t)(cur*1000));
                break;
            case 'v':
                vel = parseNumber((char*)command);
                printf("[info] Set velocity to ");
                printFloat(vel);
                printf("\r\n");
                if (motor.modeRunning != MODE_COMMAND_VELOCITY) {
                    motor.motionParams.ratedVelocity = boardConfig.velocityLimit;
                    motor.SetCtrlMode(MODE_COMMAND_VELOCITY);
                }
                motor.SetVelocitySetPoint((int32_t) (vel * (float) MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS));
                break;
            case 'p':
                pos = parseNumber((char*)command);
                printf("[info] Set position to ");
                printFloat(pos);
                printf("\r\n");
                if (motor.modeRunning != MODE_COMMAND_POSITION) {
                    motor.SetCtrlMode(MODE_COMMAND_POSITION);
                }
                motor.motionParams.ratedVelocity = (int32_t)(50 * (float)MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
                motor.SetPositionSetPoint((int32_t) (pos * (float) MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS));
                break;
            case 'h':
                motor.ApplyPosAsHomeOffset();
                break;
            case 'k':
                // k 后面应接两位字符：第一个是 p/v/i/d 之一，第二个是空格
                // 例如 "kp 50" 设置 kp=50
                {
                    float kval = parseNumber((char*)command);
                    switch (command[1]) {
                        case 'p':
                            motor.controllerConfig.dce.kp = (int32_t) kval;
                            printf("[info] Set kp = %ld\r\n", motor.controllerConfig.dce.kp);
                            break;
                        case 'v':
                            motor.controllerConfig.dce.kv = (int32_t) kval;
                            printf("[info] Set kv = %ld\r\n", motor.controllerConfig.dce.kv);
                            break;
                        case 'i':
                            motor.controllerConfig.dce.ki = (int32_t) kval;
                            printf("[info] Set ki = %ld\r\n", motor.controllerConfig.dce.ki);
                            break;
                        case 'd':
                            motor.controllerConfig.dce.kd = (int32_t) kval;
                            printf("[info] Set kd = %ld\r\n", motor.controllerConfig.dce.kd);
                            break;
                        default:
                            printf("[error] k<param>?  p/v/i/d, e.g. 'kp 50'\r\n");
                            break;
                    }
                }
                break;
            case 'o':
                printf("[info] encoder home offset: %ld\r\n", (int32_t)motor.motionParams.encoderHomeOffset);
                break;
            case 's':
                {
                    uint32_t esr = CAN1->ESR;
                    uint32_t tec = (esr >> 16U) & 0xFFU;
                    uint32_t rec = (esr >> 24U) & 0xFFU;
                    uint32_t boff = (esr & CAN_ESR_BOFF) ? 1U : 0U;
                    uint32_t epvf = (esr & CAN_ESR_EPVF) ? 1U : 0U;
                    uint32_t ewgf = (esr & CAN_ESR_EWGF) ? 1U : 0U;
                    printf("[CAN-DIAG] id=%lu ESR=0x%08lX TEC=%lu REC=%lu BOFF=%lu EPVF=%lu EWGF=%lu\r\n",
                           (unsigned long)boardConfig.canNodeId,
                           (unsigned long)esr,
                           (unsigned long)tec,
                           (unsigned long)rec,
                           (unsigned long)boff,
                           (unsigned long)epvf,
                           (unsigned long)ewgf);
                    printf("[CAN-STAT] rx=%lu rx_inv=%lu rx_dlc=%lu tx_enq=%lu tx_full=%lu tx_err=%lu\r\n",
                           (unsigned long)g_canStats.rx_frames,
                           (unsigned long)g_canStats.rx_invalid,
                           (unsigned long)g_canStats.rx_dlc_drop,
                           (unsigned long)g_canStats.tx_enq,
                           (unsigned long)g_canStats.tx_full,
                           (unsigned long)g_canStats.tx_err);
                    printf("[CAN-ERRS] err_cb=%lu bof=%lu epv=%lu ewg=%lu rx_ovr=%lu other=%lu\r\n",
                           (unsigned long)g_canStats.err_cb,
                           (unsigned long)g_canStats.bof,
                           (unsigned long)g_canStats.epv,
                           (unsigned long)g_canStats.ewg,
                           (unsigned long)g_canStats.rx_ovr,
                           (unsigned long)g_canStats.err_other);
                    printf("[MOTOR] state=%d cali=%d home=%ld tempWatch=%d\r\n",
                           (int)motor.state,
                           (motor.encoder && motor.encoder->IsCalibrated()) ? 1 : 0,
                           (long)motor.motionParams.encoderHomeOffset,
                           boardConfig.enableTempWatch ? 1 : 0);
                }
                break;
            case '@':
                doCanBridgeCommand((const char*)command);
                break;
            default:
                printf("[error] Command not found!\r\n");
                break;
        }
        UartAddReadIndex(consumeLen);
        return consumeLen;
}
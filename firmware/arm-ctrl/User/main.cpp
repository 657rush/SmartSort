#include "common_inc.h"
#include "can.h"
#include "time_utils.h"
#include "dummy_robot.h"

void CanServiceTransmit(void* argument);

// On-board Screen, can choose from hi2c2 or hi2c0(soft i2c)
SSD1306 oled(&hi2c0);
// On-board Sensor, used hi2c1
MPU6050 mpu6050(&hi2c1);
extern DummyRobot dummy;

/* Thread Definitions -----------------------------------------------------*/
osThreadId_t motionControlHandle;
void ThreadMotionControl(void* argument)
{
    for (;;)
    {
        // Suspended here until got Notification.
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (dummy.IsEnabled())
        {
            // Send control command to Motors & update Joint states
            switch (dummy.commandMode)
            {
                case DummyRobot::COMMAND_TARGET_POINT_SEQUENTIAL:
                case DummyRobot::COMMAND_TARGET_POINT_INTERRUPTABLE:
                case DummyRobot::COMMAND_CONTINUES_TRAJECTORY:
                    dummy.MoveJoints(dummy.targetJoints);
                    dummy.UpdateJointPose6D();
                    break;
                case DummyRobot::COMMAND_MOTOR_TUNING:
                    dummy.tuningHelper.Tick(10);
                    dummy.UpdateJointPose6D();
                    break;
            }
        } else
        {
            // Just update Joint states
            dummy.UpdateJointAngles();
            dummy.UpdateJointPose6D();

            // Watchdog: 每 500ms 检查一次在线状态变化
            static uint32_t lastWatchdog = 0;
            uint32_t now = HAL_GetTick();
            if (now - lastWatchdog > 500) {
                lastWatchdog = now;
                for (int i = 1; i <= 6; i++) {
                    bool wasOnline = dummy.motorJ[i]->isOnline;
                    bool nowOnline = dummy.IsMotorOnline(i);
                    if (wasOnline != nowOnline) {
                        printf("[WATCHDOG] Motor %d: %s -> %s\r\n",
                               i, wasOnline ? "ONLINE" : "OFFLINE", nowOnline ? "ONLINE" : "OFFLINE");
                        dummy.motorJ[i]->isOnline = nowOnline;
                    }
                }
            }
        }
    }
}

osThreadId_t commandDispatcherHandle;
void ThreadCommandDispatcher(void* argument)
{
    for (;;)
    {
        dummy.commandHandler.ParseCommand(dummy.commandHandler.Pop(osWaitForever));
    }
}

osThreadId_t oledTaskHandle;
extern "C" void ThreadOledUpdate(void *argument)
{
    uint32_t t = micros();
    char buf[16];
    char cmdModeNames[4][4] = {"SEQ", "INT", "TRJ", "TUN"};

    for (;;)
    {
        mpu6050.Update(true);

        oled.clearBuffer();
        oled.setFont(u8g2_font_5x8_tr);
        oled.setCursor(0, 10);
        oled.printf("IMU:%d.%03d/%d.%03d",
                    (int)mpu6050.data.ax, abs((int)(mpu6050.data.ax * 1000) % 1000),
                    (int)mpu6050.data.ay, abs((int)(mpu6050.data.ay * 1000) % 1000));
        oled.setCursor(85, 10);
        oled.printf("| FPS:%lu", 1000000 / (micros() - t));
        t = micros();

        oled.drawBox(0, 15, 128, 3);
        oled.setCursor(0, 30);
        oled.printf(">%3d|%3d|%3d|%3d|%3d|%3d",
                    (int) roundf(dummy.currentJoints.a[0]), (int) roundf(dummy.currentJoints.a[1]),
                    (int) roundf(dummy.currentJoints.a[2]), (int) roundf(dummy.currentJoints.a[3]),
                    (int) roundf(dummy.currentJoints.a[4]), (int) roundf(dummy.currentJoints.a[5]));

        oled.drawBox(40, 35, 128, 24);
        oled.setFont(u8g2_font_6x12_tr);
        oled.setDrawColor(0);
        oled.setCursor(42, 45);
        oled.printf("%4d|%4d|%4d", (int) roundf(dummy.currentPose6D.X),
                    (int) roundf(dummy.currentPose6D.Y), (int) roundf(dummy.currentPose6D.Z));
        oled.setCursor(42, 56);
        oled.printf("%4d|%4d|%4d", (int) roundf(dummy.currentPose6D.A),
                    (int) roundf(dummy.currentPose6D.B), (int) roundf(dummy.currentPose6D.C));
        oled.setDrawColor(1);
        oled.setCursor(0, 45);
        oled.printf("[XYZ]:");
        oled.setCursor(0, 56);
        oled.printf("[ABC]:");

        oled.setFont(u8g2_font_10x20_tr);
        oled.setCursor(0, 78);
        if (dummy.IsEnabled())
        {
            for (int i = 1; i <= 6; i++)
                buf[i - 1] = (dummy.jointsStateFlag & (1 << i) ? '*' : '_');
            buf[6] = 0;
            oled.printf("[%s] %s", cmdModeNames[dummy.commandMode - 1], buf);
        } else
        {
            oled.printf("[%s] %s", cmdModeNames[dummy.commandMode - 1], "======");
        }

        oled.sendBuffer();
    }
}

/* Default Entry -------------------------------------------------------*/
void Main(void)
{
    printf("[Main] Calling StartUartServer()...\r\n");
    StartUartServer();

    // 启动CAN1服务
    printf("[Main] Calling StartCanServer(CAN1)...\r\n");
    if (StartCanServer(CAN1))
    {
        printf("[Main] StartCanServer(CAN1) succeeded.\r\n");
    }
    else
    {
        printf("[Main] StartCanServer(CAN1) FAILED!\r\n");
    }

    // 等电机完全 boot（电机通常需要 300~500ms 启动，预留充足余量）
    printf("[Main] Waiting 800ms for motor boot...\r\n");
    osDelay(800);

    const osThreadAttr_t txTaskAttributes = {
        .name = "CanTx",
        .stack_size = 1000,
        .priority = osPriorityNormal,  // 与协议任务同级，互锁不会造成优先级反转
    };
    osThreadId_t canTxTask = osThreadNew(CanServiceTransmit, nullptr, &txTaskAttributes);
    printf("[Main] CanTx created: %s\r\n", canTxTask ? "OK" : "FAILED");
    if (!canTxTask)
    {
        printf("[Main] ERROR: CAN transmit service not running\r\n");
        return;
    }

    // Init Robot (内部会 DiscoverMotors + 设置默认模式/速度)
    dummy.Init();  // 发送服务先于 Discover/配置命令启动

    // Init IMU.
    do
    {
        mpu6050.Init();
        osDelay(100);
    } while (!mpu6050.testConnection());
    mpu6050.InitFilter(200, 100, 50);

    // Init OLED 128x80.
    oled.Init();

    const osThreadAttr_t oledTask_attributes = {
            .name = "OledTask",
            .stack_size = 2000,
            .priority = (osPriority_t) osPriorityNormal,   // should >= Normal
    };
    oledTaskHandle = osThreadNew(ThreadOledUpdate, nullptr, &oledTask_attributes);

    const osThreadAttr_t cmdTask_attributes = {
            .name = "CmdDispatch",
            .stack_size = 3072,
            .priority = (osPriority_t) osPriorityNormal,
    };
    commandDispatcherHandle = osThreadNew(ThreadCommandDispatcher, nullptr, &cmdTask_attributes);
    printf("[Main] CommandDispatcher created: %s\r\n", commandDispatcherHandle ? "OK" : "FAILED");

    printf("[Main] All tasks created. Main() exit.\r\n");
}
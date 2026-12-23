/**
  ******************************************************************************
  * @file    encoder_calibrator_base.cpp
  * @brief   编码器校准器基类实现文件
  * @details 实现编码器自动校准状态机、数据采集和校准查找表生成
  ******************************************************************************
  */

#include <stdio.h>
#include <valarray>
#include <stockpile_f103cb.h>
#include "encoder_calibrator_base.h"

/**
  * @brief 环形数据平均值计算
  * @param _data 数据数组
  * @param _length 数据长度
  * @param _cyc 周期（如编码器分辨率16384）
  * @return 考虑环形回绕的平均值
  *
  * 算法说明：
  * 对于环形数据（如角度0~360度），普通平均可能产生错误结果
  * 例如：359度和1度的普通平均是180度，但实际应该是0度
  *
  * 处理方法：
  * 1. 以第一个数据为基准
  * 2. 判断其他数据是否跨越零点
  * 3. 对于跨越零点的数据进行偏移修正
  * 4. 计算平均值后再调整回正确范围
  */
int32_t EncoderCalibratorBase::CycleDataAverage(const uint16_t* _data, uint16_t _length, int32_t _cyc)
{
    int32_t sumData = 0;
    int32_t subData;
    int32_t diffData;

    // 第一个数据作为基准
    sumData += (int32_t) _data[0];

    for (uint16_t i = 1; i < _length; i++)
    {
        diffData = (int32_t) _data[i];
        subData = (int32_t) _data[i] - (int32_t) _data[0];

        /**
         * 判断是否跨越零点：
         * - 如果差值 > cyc/2：表示数据从高值回绕到低值，需要减去周期
         * - 如果差值 < -cyc/2：表示数据从低值回绕到高值，需要加上周期
         */
        if (subData > (_cyc >> 1))
            diffData = (int32_t) _data[i] - _cyc;
        if (subData < (-_cyc >> 1))
            diffData = (int32_t) _data[i] + _cyc;

        sumData += diffData;
    }

    // 计算平均值
    sumData = sumData / _length;

    // 确保结果在有效范围内
    if (sumData < 0) sumData += _cyc;
    if (sumData > _cyc) sumData -= _cyc;

    return sumData;
}

/**
  * @brief 校准数据校验
  * @details 检查采样数据的连续性、方向和相位正确性
  *
  * 校验流程：
  * 1. 对正反向数据取平均（消除机械间隙）
  * 2. 检测运动方向
  * 3. 检查数据连续性（每步增量是否合理）
  * 4. 检测编码器零点位置和步进相位
  */
void EncoderCalibratorBase::CalibrationDataCheck()
{
    uint32_t count;
    int32_t subData;

    // 计算每步的平均分辨率
    int32_t calibSampleResolution = motor->encoder->RESOLUTION / MOTOR_ONE_CIRCLE_HARD_STEPS;

    /**
     * 步骤1：对正反向数据取平均
     * 目的：消除机械间隙带来的误差
     */
    for (count = 0; count < MOTOR_ONE_CIRCLE_HARD_STEPS + 1; count++)
    {
        sampleDataAverageForward[count] = (uint16_t) CycleAverage(
                (int32_t) sampleDataAverageForward[count],
                (int32_t) sampleDataAverageBackward[count],
                motor->encoder->RESOLUTION);
    }
    printf("[CALI] Averaged forward+backward: key samples ->\r\n");
    printf("[CALI]   avg[0]=%4lu, avg[50]=%4lu, avg[100]=%4lu, avg[150]=%4lu, avg[199]=%4lu\r\n",
           (uint32_t) sampleDataAverageForward[0],
           (uint32_t) sampleDataAverageForward[50],
           (uint32_t) sampleDataAverageForward[100],
           (uint32_t) sampleDataAverageForward[150],
           (uint32_t) sampleDataAverageForward[199]);

    /**
     * 步骤2：检测运动方向
     * 通过比较首尾数据的差值判断方向
     */
    printf("[CALI] ========== DataCheck Debug ==========\r\n");
    printf("[CALI] RESOLUTION=%ld, HARD_STEPS=%d, calibSampleResolution=%ld\r\n",
           motor->encoder->RESOLUTION, MOTOR_ONE_CIRCLE_HARD_STEPS, calibSampleResolution);
    printf("[CALI] First sample[0]=%lu, Last sample[%d]=%lu\r\n",
           (uint32_t)sampleDataAverageForward[0], MOTOR_ONE_CIRCLE_HARD_STEPS - 1,
           (uint32_t)sampleDataAverageForward[MOTOR_ONE_CIRCLE_HARD_STEPS - 1]);

    subData = CycleSubtract(
            (int32_t) sampleDataAverageForward[1],
            (int32_t) sampleDataAverageForward[0],
            motor->encoder->RESOLUTION);

    printf("[CALI] Direction check: subData=%ld (0=static, >0=forward, <0=backward)\r\n", subData);

    if (subData == 0)
    {
        printf("[CALI] ERROR: subData==0, no movement detected!\r\n");
        errorCode = CALI_ERROR_AVERAGE_DIR;  // 方向检测失败
        return;
    } else
    {
        goDirection = subData > 0;  // true=正向，false=反向
        printf("[CALI] goDirection=%d (1=forward, 0=backward)\r\n", goDirection);
    }

    /**
     * 步骤3：检查数据连续性
     * 确保每步的增量在合理范围内：
     * - 增量不能太大（超过1.5倍预期分辨率）
     * - 增量不能太小（小于0.5倍预期分辨率）
     * - 增量不能为0
     * - 增量方向必须一致
     */
    for (count = 1; count < MOTOR_ONE_CIRCLE_HARD_STEPS; count++)
    {
        subData = CycleSubtract(
                (int32_t) sampleDataAverageForward[count],
                (int32_t) sampleDataAverageForward[count - 1],
                motor->encoder->RESOLUTION);

        // 检查增量是否过大
        if (abs(subData) > (calibSampleResolution * 3 / 2))
        {
            printf("[CALI] ERROR[CONTINUTY]: count=%lu, subData=%ld (too large, limit=%ld)\r\n",
                   count, subData, (int32_t)(calibSampleResolution * 3 / 2));
            errorCode = CALI_ERROR_AVERAGE_CONTINUTY;
            return;
        }

        // 检查增量是否过小
        if (abs(subData) < (calibSampleResolution * 1 / 2))
        {
            printf("[CALI] ERROR[CONTINUTY]: count=%lu, subData=%ld (too small, limit=%ld)\r\n",
                   count, subData, (int32_t)(calibSampleResolution * 1 / 2));
            errorCode = CALI_ERROR_AVERAGE_CONTINUTY;
            return;
        }

        // 检查增量是否为0
        if (subData == 0)
        {
            printf("[CALI] ERROR[DIR]: count=%lu, subData=0 (zero increment)\r\n", count);
            errorCode = CALI_ERROR_AVERAGE_DIR;
            return;
        }

        // 检查方向一致性
        if ((subData > 0) && (!goDirection))
        {
            printf("[CALI] ERROR[DIR]: count=%lu, subData=%ld, goDirection=%d (mismatch!)\r\n",
                   count, subData, goDirection);
            errorCode = CALI_ERROR_AVERAGE_DIR;
            return;
        }
        if ((subData < 0) && (goDirection))
        {
            printf("[CALI] ERROR[DIR]: count=%lu, subData=%ld, goDirection=%d (mismatch!)\r\n",
                   count, subData, goDirection);
            errorCode = CALI_ERROR_AVERAGE_DIR;
            return;
        }
    }

    printf("[CALI] Continuity check passed for %d steps\r\n", MOTOR_ONE_CIRCLE_HARD_STEPS - 1);

    /**
     * 步骤4：检测编码器零点位置和步进相位
     * 编码器角度从最大值回绕到0的位置即为零点
     * 正常情况下应该只有一个零点
     */
    uint32_t step_num = 0;
    printf("[CALI] Zero point detection: goDirection=%d\r\n", goDirection);
    if (goDirection)
    {
        // 正向旋转：找角度从大变小的点（跨越零点）
        for (count = 0; count < MOTOR_ONE_CIRCLE_HARD_STEPS; count++)
        {
            subData = (int32_t) sampleDataAverageForward[CycleMod(count + 1, MOTOR_ONE_CIRCLE_HARD_STEPS)] -
                      (int32_t) sampleDataAverageForward[CycleMod(count, MOTOR_ONE_CIRCLE_HARD_STEPS)];

            // 发现角度回绕（从高值跳到低值）
            if (subData < 0)
            {
                step_num++;
                rcdX = (int32_t) count;  // 记录零点位置
                rcdY = (motor->encoder->RESOLUTION - 1) -
                       sampleDataAverageForward[CycleMod(rcdX, MOTOR_ONE_CIRCLE_HARD_STEPS)];
                printf("[CALI] Zero point #%lu: count=%lu, rcdX=%ld, rcdY=%ld, subData=%ld\r\n",
                       step_num, count, rcdX, rcdY, subData);
            }
        }
    } else
    {
        // 反向旋转：找角度从小变大的点（跨越零点）
        for (count = 0; count < MOTOR_ONE_CIRCLE_HARD_STEPS; count++)
        {
            subData = (int32_t) sampleDataAverageForward[CycleMod(count + 1, MOTOR_ONE_CIRCLE_HARD_STEPS)] -
                      (int32_t) sampleDataAverageForward[CycleMod(count, MOTOR_ONE_CIRCLE_HARD_STEPS)];

            // 发现角度回绕（从低值跳到高值）
            if (subData > 0)
            {
                step_num++;
                rcdX = (int32_t) count;
                rcdY = (motor->encoder->RESOLUTION - 1) -
                       sampleDataAverageForward[CycleMod(rcdX + 1, MOTOR_ONE_CIRCLE_HARD_STEPS)];
                printf("[CALI] Zero point #%lu: count=%lu, rcdX=%ld, rcdY=%ld, subData=%ld\r\n",
                       step_num, count, rcdX, rcdY, subData);
            }
        }
    }

    printf("[CALI] Zero point detection: step_num=%lu (expected 1)\r\n", step_num);

    // 正常情况下应该只有一个零点
    if (step_num != 1)
    {
        printf("[CALI] ERROR[PHASE_STEP]: step_num=%lu != 1\r\n", step_num);
        errorCode = CALI_ERROR_PHASE_STEP;
        return;
    }

    // 校验通过
    printf("[CALI] ========== DataCheck Passed ==========\r\n");
    errorCode = CALI_NO_ERROR;
}

/**
  * @brief 速度控制模式
  * @details 简单的开环速度控制，用于手动校准或测试
  *          每次调用位置增加10，实现匀速旋转
  */
void EncoderCalibratorBase::VelocityControl()
{
    goPosition += 10;
    motor->driver->SetFocCurrentVector(goPosition, motor->motionParams.caliCurrent);
}

/**
  * @brief 20kHz中断回调函数
  * @details 执行校准状态机，控制电机运动和数据采集
  *
  * 校准状态机流程：
  * 1. CALI_DISABLE: 等待触发，设置初始参数
  * 2. CALI_FORWARD_PREPARE: 正向旋转一圈找零点
  * 3. CALI_FORWARD_MEASURE: 正向旋转并采集数据
  * 4. CALI_BACKWARD_RETURN: 继续正向旋转一段距离
  * 5. CALI_BACKWARD_GAP_DISMISS: 反向消除机械间隙
  * 6. CALI_BACKWARD_MEASURE: 反向旋转并采集数据
  * 7. CALI_CALCULATING: 停止电机，等待主循环处理
  */
void EncoderCalibratorBase::Tick20kHz()
{
    // 更新编码器角度
    motor->encoder->UpdateAngle();

    switch (state)
    {
        case CALI_DISABLE:
            if (isTriggered)
            {
                printf("Encoder Calibration Start\r\n");
                printf("[DEBUG] caliCurrent = %ld mA\r\n", motor->motionParams.caliCurrent);

                // 设置初始电流（校准电流较小，避免发热）
                motor->driver->SetFocCurrentVector(goPosition, motor->motionParams.caliCurrent);

                // 设置起始位置为一圈
                goPosition = MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
                sampleCount = 0;
                state = CALI_FORWARD_PREPARE;
                errorCode = CALI_NO_ERROR;
            }
            break;

        case CALI_FORWARD_PREPARE:
            // 正向粗调旋转，速度较快
            goPosition += AUTO_CALIB_SPEED;
            // printf("[DEBUG] FWD_PREPARE: pos=%lu\r\n", goPosition);
            motor->driver->SetFocCurrentVector(goPosition, motor->motionParams.caliCurrent);

            // 完成一圈后进入测量阶段
            if (goPosition == 2 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS)
            {
                printf("CALI_FORWARD_PREPARE Complete!!\r\n");
                printf("[CALI] >>> ENTER FORWARD_MEASURE: targetEnd=%lu, sampleCount target=%d\r\n",
                       (uint32_t)(2 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS), MOTOR_ONE_CIRCLE_HARD_STEPS);
                goPosition = MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS;
                state = CALI_FORWARD_MEASURE;
            }
            break;

        case CALI_FORWARD_MEASURE:
            // 正向精细测量，速度较慢
            if ((goPosition % SOFT_DIVIDE_NUM) == 0)
            {
                // 到达步进边界，采集编码器数据
                sampleDataRaw[sampleCount++] = motor->encoder->angleData.rawAngle;

                if (sampleCount == EncoderCalibratorBase::SAMPLE_COUNTS_PER_STEP)
                {
                    // 完成一个步进的采样，计算平均值
                    uint16_t stepIndex =
                            (goPosition - MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS) / SOFT_DIVIDE_NUM;
                    sampleDataAverageForward[stepIndex]
                            = CycleDataAverage(sampleDataRaw, EncoderCalibratorBase::SAMPLE_COUNTS_PER_STEP,
                                               motor->encoder->RESOLUTION);

                    // 关键节点打印：起点、25%/50%/75%、终点
                    if (stepIndex == 0 || stepIndex == 49 || stepIndex == 50 ||
                        stepIndex == 99 || stepIndex == 100 || stepIndex == 149 ||
                        stepIndex == 150 || stepIndex == (MOTOR_ONE_CIRCLE_HARD_STEPS - 1))
                    {
                        printf("[CALI] FWD sample: step=%3u/%d, raw=%4lu, avg=%4lu\r\n",
                               stepIndex, MOTOR_ONE_CIRCLE_HARD_STEPS,
                               (uint32_t) motor->encoder->angleData.rawAngle,
                               (uint32_t) sampleDataAverageForward[stepIndex]);
                    }

                    sampleCount = 0;
                    goPosition += FINE_TUNE_CALIB_SPEED;
                }
            } else
            {
                goPosition += FINE_TUNE_CALIB_SPEED;
            }

            // 设置FOC电流矢量
            motor->driver->SetFocCurrentVector(goPosition, motor->motionParams.caliCurrent);

            // 完成正向测量
            if (goPosition > (2 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS))
            {
                printf("CALI_FORWARD_MEASURE Complete!! Go to CALI_BACKWARD_RETURN\r\n");
                printf("[CALI] >>> ENTER BACKWARD_RETURN: overShootSteps=20\r\n");
                state = CALI_BACKWARD_RETURN;
            }
            break;

        case CALI_BACKWARD_RETURN:
            // 继续正向旋转一段距离（为了消除反向间隙）
            goPosition += FINE_TUNE_CALIB_SPEED;
            motor->driver->SetFocCurrentVector(goPosition, motor->motionParams.caliCurrent);

            // 旋转超过一圈加20步的位置
            if (goPosition == (2 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS + SOFT_DIVIDE_NUM * 20))
            {
                printf("CALI_BACKWARD_RETURN Complete!! Go to CALI_BACKWARD_GAP_DISMISS\r\n");
                printf("[CALI] >>> ENTER GAP_DISMISS: returning 20 steps backward to settle gear gap\r\n");
                state = CALI_BACKWARD_GAP_DISMISS;
            }
            break;

        case CALI_BACKWARD_GAP_DISMISS:
            // 反向旋转消除机械间隙
            goPosition -= FINE_TUNE_CALIB_SPEED;
            motor->driver->SetFocCurrentVector(goPosition, motor->motionParams.caliCurrent);

            // 回到一圈位置
            if (goPosition == (2 * MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS))
            {
                printf("CALI_BACKWARD_GAP_DISMISS Complete!! Go to CALI_BACKWARD_MEASURE\r\n");
                printf("[CALI] >>> ENTER BACKWARD_MEASURE: scanning reverse direction\r\n");
                state = CALI_BACKWARD_MEASURE;
            }
            break;

        case CALI_BACKWARD_MEASURE:
            // 反向精细测量
            if ((goPosition % SOFT_DIVIDE_NUM) == 0)
            {
                // 到达步进边界，采集编码器数据
                sampleDataRaw[sampleCount++] = motor->encoder->angleData.rawAngle;

                if (sampleCount == EncoderCalibratorBase::SAMPLE_COUNTS_PER_STEP)
                {
                    // 完成一个步进的采样，计算平均值
                    uint16_t stepIndex = (goPosition - MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS) / SOFT_DIVIDE_NUM;
                    sampleDataAverageBackward[stepIndex]
                            = CycleDataAverage(sampleDataRaw, EncoderCalibratorBase::SAMPLE_COUNTS_PER_STEP,
                                               motor->encoder->RESOLUTION);

                    // 关键节点打印：起点、25%/50%/75%、终点
                    if (stepIndex == 0 || stepIndex == 49 || stepIndex == 50 ||
                        stepIndex == 99 || stepIndex == 100 || stepIndex == 149 ||
                        stepIndex == 150 || stepIndex == (MOTOR_ONE_CIRCLE_HARD_STEPS - 1))
                    {
                        printf("[CALI] BWD sample: step=%3u/%d, raw=%4lu, avg=%4lu\r\n",
                               stepIndex, MOTOR_ONE_CIRCLE_HARD_STEPS,
                               (uint32_t) motor->encoder->angleData.rawAngle,
                               (uint32_t) sampleDataAverageBackward[stepIndex]);
                    }

                    sampleCount = 0;
                    goPosition -= FINE_TUNE_CALIB_SPEED;
                }
            } else
            {
                goPosition -= FINE_TUNE_CALIB_SPEED;
            }

            // 设置FOC电流矢量
            motor->driver->SetFocCurrentVector(goPosition, motor->motionParams.caliCurrent);

            // 完成反向测量
            if (goPosition < MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS)
            {
                printf("CALI_BACKWARD_MEASURE Complete!! Go to CALI_CALCULATING\r\n");
                printf("[CALI] >>> ENTER CALCULATING: average forward + backward, build LUT\r\n");
                state = CALI_CALCULATING;
            }
            break;

        case CALI_CALCULATING:
            // 停止电机，等待主循环处理数据
            motor->driver->SetFocCurrentVector(0, 0);
            break;

        default:
            break;
    }
}

/**
  * @brief 主循环回调函数
  * @details 在校准完成后计算校准数据并写入Flash
  *
  * 处理流程：
  * 1. 等待状态进入CALI_CALCULATING
  * 2. 调用CalibrationDataCheck()校验数据
  * 3. 如果校验通过，生成校准查找表并写入Flash
  * 4. 更新编码器校准状态
  * 5. 触发系统复位使校准生效
  */
void EncoderCalibratorBase::TickMainLoop()
{
    int32_t dataI32;
    uint16_t dataU16;

    // 只在计算阶段处理
    if (state != CALI_CALCULATING)
        return;

    printf("[CALI] TickMainLoop started\r\n");

    // 停止电机
    motor->driver->Sleep();
    printf("[CALI] Motor stopped\r\n");

    // 校验校准数据
    CalibrationDataCheck();
    printf("[CALI] DataCheck result: errorCode=%d\r\n", errorCode);

    if (errorCode == CALI_NO_ERROR)
    {
        int32_t stepX, stepY;
        resultNum = 0;

        // 用于调试：记录关键位置的 LUT 数值
        const uint16_t samplePoints[] = {0, 4096, 8192, 12288, 16383};
        const int samplePointsCount = sizeof(samplePoints) / sizeof(samplePoints[0]);
        uint16_t lutSamples[5] = {0};
        int lutSampleCursor = 0;
        uint32_t nextSampleTarget = samplePoints[lutSampleCursor];

        printf("[CALI] LUT build: rcdX=%ld, rcdY=%ld, goDirection=%d\r\n",
               rcdX, rcdY, goDirection);
        printf("[CALI] LUT build: writing %lu entries to Flash...\r\n",
               (uint32_t) motor->encoder->RESOLUTION);

        // 准备写入Flash
        ClearFlash();
        BeginWriteFlash();

        /**
         * 生成校准查找表：
         * - 输入：编码器原始角度（0~RESOLUTION-1）
         * - 输出：校准后的角度（映射到电机机械角度）
         *
         * 算法：线性插值
         * 在每个机械步进区间内，将编码器角度线性映射到步进位置
         */
        if (goDirection)
        {
            // 正向旋转：从零点开始递增
            for (stepX = rcdX; stepX < rcdX + MOTOR_ONE_CIRCLE_HARD_STEPS + 1; stepX++)
            {
                // 计算当前步进区间的编码器角度跨度
                dataI32 = CycleSubtract(
                        sampleDataAverageForward[CycleMod(stepX + 1, MOTOR_ONE_CIRCLE_HARD_STEPS)],
                        sampleDataAverageForward[CycleMod(stepX, MOTOR_ONE_CIRCLE_HARD_STEPS)],
                        motor->encoder->RESOLUTION);

                if (stepX == rcdX)
                {
                    // 第一个区间（从零点开始）
                    for (stepY = rcdY; stepY < dataI32; stepY++)
                    {
                        dataU16 = CycleMod(
                                SOFT_DIVIDE_NUM * stepX +
                                SOFT_DIVIDE_NUM * stepY / dataI32,
                                MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
                        WriteFlash16bitsAppend(dataU16);
                        resultNum++;
                        // 记录关键位置
                        if (resultNum - 1 == nextSampleTarget) {
                            lutSamples[lutSampleCursor] = dataU16;
                            lutSampleCursor++;
                            if (lutSampleCursor < samplePointsCount)
                                nextSampleTarget = samplePoints[lutSampleCursor];
                        }
                    }
                } else if (stepX == rcdX + MOTOR_ONE_CIRCLE_HARD_STEPS)
                {
                    // 最后一个区间（到零点结束）
                    for (stepY = 0; stepY < rcdY; stepY++)
                    {
                        dataU16 = CycleMod(
                                SOFT_DIVIDE_NUM * stepX +
                                SOFT_DIVIDE_NUM * stepY / dataI32,
                                MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
                        WriteFlash16bitsAppend(dataU16);
                        resultNum++;
                        if (resultNum - 1 == nextSampleTarget) {
                            lutSamples[lutSampleCursor] = dataU16;
                            lutSampleCursor++;
                            if (lutSampleCursor < samplePointsCount)
                                nextSampleTarget = samplePoints[lutSampleCursor];
                        }
                    }
                } else
                {
                    // 中间区间
                    for (stepY = 0; stepY < dataI32; stepY++)
                    {
                        dataU16 = CycleMod(
                                SOFT_DIVIDE_NUM * stepX +
                                SOFT_DIVIDE_NUM * stepY / dataI32,
                                MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
                        WriteFlash16bitsAppend(dataU16);
                        resultNum++;
                        if (resultNum - 1 == nextSampleTarget) {
                            lutSamples[lutSampleCursor] = dataU16;
                            lutSampleCursor++;
                            if (lutSampleCursor < samplePointsCount)
                                nextSampleTarget = samplePoints[lutSampleCursor];
                        }
                    }
                }
            }
        } else
        {
            // 反向旋转：从零点开始递减
            for (stepX = rcdX + MOTOR_ONE_CIRCLE_HARD_STEPS; stepX > rcdX - 1; stepX--)
            {
                dataI32 = CycleSubtract(
                        sampleDataAverageForward[CycleMod(stepX, MOTOR_ONE_CIRCLE_HARD_STEPS)],
                        sampleDataAverageForward[CycleMod(stepX + 1, MOTOR_ONE_CIRCLE_HARD_STEPS)],
                        motor->encoder->RESOLUTION);

                if (stepX == rcdX + MOTOR_ONE_CIRCLE_HARD_STEPS)
                {
                    // 第一个区间
                    for (stepY = rcdY; stepY < dataI32; stepY++)
                    {
                        dataU16 = CycleMod(
                                SOFT_DIVIDE_NUM * (stepX + 1) -
                                SOFT_DIVIDE_NUM * stepY / dataI32,
                                MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
                        WriteFlash16bitsAppend(dataU16);
                        resultNum++;
                        if (resultNum - 1 == nextSampleTarget) {
                            lutSamples[lutSampleCursor] = dataU16;
                            lutSampleCursor++;
                            if (lutSampleCursor < samplePointsCount)
                                nextSampleTarget = samplePoints[lutSampleCursor];
                        }
                    }
                } else if (stepX == rcdX)
                {
                    // 最后一个区间
                    for (stepY = 0; stepY < rcdY; stepY++)
                    {
                        dataU16 = CycleMod(
                                SOFT_DIVIDE_NUM * (stepX + 1) -
                                SOFT_DIVIDE_NUM * stepY / dataI32,
                                MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
                        WriteFlash16bitsAppend(dataU16);
                        resultNum++;
                        if (resultNum - 1 == nextSampleTarget) {
                            lutSamples[lutSampleCursor] = dataU16;
                            lutSampleCursor++;
                            if (lutSampleCursor < samplePointsCount)
                                nextSampleTarget = samplePoints[lutSampleCursor];
                        }
                    }
                } else
                {
                    // 中间区间
                    for (stepY = 0; stepY < dataI32; stepY++)
                    {
                        dataU16 = CycleMod(
                                SOFT_DIVIDE_NUM * (stepX + 1) -
                                SOFT_DIVIDE_NUM * stepY / dataI32,
                                MOTOR_ONE_CIRCLE_SUBDIVIDE_STEPS);
                        WriteFlash16bitsAppend(dataU16);
                        resultNum++;
                        if (resultNum - 1 == nextSampleTarget) {
                            lutSamples[lutSampleCursor] = dataU16;
                            lutSampleCursor++;
                            if (lutSampleCursor < samplePointsCount)
                                nextSampleTarget = samplePoints[lutSampleCursor];
                        }
                    }
                }
            }
        }

        // 打印关键位置的 LUT 数据
        printf("[CALI] LUT key samples (rawAngle -> rectifiedAngle):\r\n");
        for (int i = 0; i < samplePointsCount; i++) {
            printf("[CALI]   raw=%5u -> rect=%5u  (%.2f%% of circle)\r\n",
                   samplePoints[i], lutSamples[i],
                   (float) samplePoints[i] * 100.0f / 16384.0f);
        }

        // 完成写入
        EndWriteFlash();
        printf("[CALI] Flash write completed, resultNum=%lu, RESOLUTION=%ld\r\n", 
               resultNum, motor->encoder->RESOLUTION);

        // 检查生成的数据数量是否正确
        if (resultNum != motor->encoder->RESOLUTION) {
            errorCode = CALI_ERROR_ANALYSIS_QUANTITY;
            printf("[CALI] ERROR: resultNum mismatch!\r\n");
        } else {
            // 回读 Flash 验证关键位置数据（直接用 volatile 指针读取）
            printf("[CALI] Verifying Flash content (reading back key positions):\r\n");
            const volatile uint16_t *flashPtr =
                    (const volatile uint16_t *) STOCKPILE_APP_CALI_ADDR;
            for (int i = 0; i < samplePointsCount; i++) {
                uint16_t readBack = flashPtr[samplePoints[i]];
                printf("[CALI]   raw=%5u -> flash=%5u (built=%5u) %s\r\n",
                       samplePoints[i], readBack, lutSamples[i],
                       (readBack == lutSamples[i]) ? "OK" : "MISMATCH!");
            }
        }
    }

    // 更新编码器校准状态
    if (errorCode == CALI_NO_ERROR)
    {
        motor->encoder->angleData.rectifyValid = true;
        printf("[CALI] SUCCESS: Calibration data valid, triggering reset...\r\n");
    } else
    {
        motor->encoder->angleData.rectifyValid = false;
        printf("[CALI] FAILED: Clearing Flash, errorCode=%d\r\n", errorCode);
        ClearFlash();  // 清除无效数据
    }

    // 设置电机为堵转状态（停止）
    motor->isStalled = true;

    // 重置状态机
    state = CALI_DISABLE;
    isTriggered = false;

    // 校准成功后复位系统，使校准数据生效
    if (errorCode == CALI_NO_ERROR)
        HAL_NVIC_SystemReset();
}

/**
  * @brief 环形模运算
  * @param _a 被除数
  * @param _b 模数
  * @return (_a + _b) % _b
  * @details 确保结果非负，即使_a为负数也能得到正确结果
  */
uint32_t EncoderCalibratorBase::CycleMod(uint32_t _a, uint32_t _b)
{
    return (_a + _b) % _b;
}

/**
  * @brief 环形减法
  * @param _a 被减数
  * @param _b 减数
  * @param _cyc 周期
  * @return 在环形空间中的差值
  *
  * 算法说明：
  * 对于环形数据，差值可能跨越零点
  * 例如：在周期为10的环形中，1 - 9 = 2（因为10+1-9=2）
  *
  * 处理方法：
  * - 如果差值 > cyc/2：减去周期
  * - 如果差值 < -cyc/2：加上周期
  */
int32_t EncoderCalibratorBase::CycleSubtract(int32_t _a, int32_t _b, int32_t _cyc)
{
    int32_t sub_data;

    sub_data = _a - _b;
    if (sub_data > (_cyc >> 1)) sub_data -= _cyc;
    if (sub_data < (-_cyc >> 1)) sub_data += _cyc;
    return sub_data;
}

/**
  * @brief 环形平均值
  * @param _a 值1
  * @param _b 值2
  * @param _cyc 周期
  * @return 在环形空间中的平均值
  *
  * 算法说明：
  * 对于环形数据，普通平均可能产生错误结果
  * 例如：359度和1度的普通平均是180度，但实际应该是0度
  *
  * 处理方法：
  * 1. 计算差值
  * 2. 如果差值超过半周期，说明跨越零点
  * 3. 调整平均值到正确位置
  */
int32_t EncoderCalibratorBase::CycleAverage(int32_t _a, int32_t _b, int32_t _cyc)
{
    int32_t sub_data;
    int32_t ave_data;

    sub_data = _a - _b;
    ave_data = (_a + _b) >> 1;

    // 如果差值超过半周期，说明跨越零点
    if (abs(sub_data) > (_cyc >> 1))
    {
        // 调整平均值
        if (ave_data >= (_cyc >> 1))
            ave_data -= (_cyc >> 1);
        else
            ave_data += (_cyc >> 1);
    }

    return ave_data;
}
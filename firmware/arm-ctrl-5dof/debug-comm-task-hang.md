# Debug Session: comm-task-hang

**Status**: [OPEN]
**Target**: `d:\Work\TraeCN\robot_arm_ctrl\Bsp\Communication\communication.cpp`
**Symptom**: 程序卡死在 `InitCommunication()` 中，串口只输出到 `[Comm] InitCommunication: creating commTask thread...`，下一行 `commTask handle = ...` 未能打印。

---

## 1. 现象 (Observed)

```
[Main] Initialize protocol.
[Comm] InitCommunication: enter
[Comm] InitCommunication: creating commTask thread...
[Comm] InitCom  <-- 在此截断/卡死
```

注意：
- "creating..." 这行**完整打印**了（说明在 `osThreadNew` 返回之前一切正常）
- 紧接的 `printf("...commTask handle...")` **只输出了开头**就停止了
- 因此问题在 `osThreadNew` 调用期间或刚返回后

---

## 2. 假设 (Hypotheses)

| # | 假设 | 验证方式 |
|---|------|---------|
| H1 | **`commTask_attributes.stack_size = 45000` 过大导致内存分配失败/HardFault**。STM32F4 系列典型 RAM 仅 192~256KB，单独一个线程 45KB 栈极易触发 `pvPortMalloc` 失败或堆碎片化 | 临时调小 `stack_size` 看是否通过；或查询剩余 heap |
| H2 | **`osThreadNew` 内部触发了 HardFault**（如未对齐、SVC 异常被屏蔽）| 检查是否有 `HardFault_Handler` 输出；尝试捕获 LR/PC |
| H3 | **新线程刚启动就 HardFault**（如 `CommunicationTask` 入口或 CMSIS-RTOS2 调度器数据被破坏）| 在 `CommunicationTask` 入口加 `printf`（已加），但本轮日志根本未到达 |
| H4 | **Printf 缓冲问题**：`osThreadNew` 内部关闭/重映射了中断或 stdout，导致后续 printf 写不出去 | 在 main 末尾轮询空打 `\r\n` 验证 stdout 是否还活着 |
| H5 | **进入 `osThreadNew` 时 SVC/PendSV 被关**，导致调度器死锁 | 几乎不会出现，优先级低 |

**最可能**: **H1 (45KB 栈太大)**。这是 `comm_task_attributes` 中一个非常显眼的可疑点——嵌入式 FreeRTOS 线程栈通常 1~4KB，45KB 几乎肯定超出可用堆。

---

## 3. 当前 Instrumentation

已在 [communication.cpp](file:///d:/Work/TraeCN/robot_arm_ctrl/Bsp/Communication/communication.cpp) 添加：
- `InitCommunication` 入口/出口
- `osThreadNew` 前后 + 返回值打印
- 等待循环每 1 秒打印心跳
- `CommunicationTask` 内 `CommitProtocol` / `StartUartServer` / `StartCanServer` 前后

但本轮日志在 `osThreadNew` 期间中断 → 需要更细粒度的探针。

---

## 4. 下一步 Instrumentation (计划)

1. 减小 `commTask_attributes.stack_size`，看程序是否前进 → 验证 H1
2. 在 `osThreadNew` 返回后**立刻**调用一个最小 `printf("[A]\r\n")`，排除后续 printf 链式问题
3. 如果有 HardFault_Handler，临时改成 `printf("[HF]\r\n"); while(1);` 抓 HardFault
4. 打印 `xPortGetFreeHeapSize()` 看剩余堆（如果在工程中可用）

---

## 5. 修复方案 (待证据确认)

如果 H1 成立，最小修复：
- 把 `commTask_attributes.stack_size` 从 `45000` 调整为合理值（通常 2048~8192）
- 若 `CommitProtocol` 真的要很大栈（递归构建 ObjTree），可拆解或增加 `configTOTAL_HEAP_SIZE`

---

## 6. Evidence Log (待用户回填)

> 用户实跑串口输出：
> （待补充）

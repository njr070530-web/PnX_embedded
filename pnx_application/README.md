# pnx_application

应用算法层（无 RTOS 线程）：云台、轮腿、视觉协议等纯逻辑。

## 子目录

| 路径 | 说明 |
|------|------|
| `gimbal/` | `GimbalControl` 模板 |
| `wheel_legged/` | VMC、LQR、里程计 |
| `vision/` | `VisionProcessor`、`VisionTxBuilder` |

## 依赖

- `pnx_devices`、`pnx_libraries`、`pnx_modules`（消息类型）

## CMake 目标

`pnx_application`（静态库）

## Submodule

```bash
git submodule add <url> pnx_application
```

## 约定

- 头文件放 `*/include/`，实现放 `*/src/`
- 线程与话题订阅在 `pnx_tasks`，本层不创建线程

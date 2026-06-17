# pnx_tasks

固件任务与启动编排：bootstrap、各 control task、USB 消息注册。

## 职责

- `pnx_application_bootstrap()` — MX `App_ThreadX_Init` USER CODE 调用
- `service_bootstrap()` — `os::init`、模块 init、USB 注册
- `task_bootstrap()` — 云台 / 视觉 TX / 轮腿任务

## 依赖

- `pnx_application`、`pnx_modules`、`pnx_usb`、`pnx_devices`、`pnx_os`
- `pnx_configs`

## CMake 目标

`pnx_tasks`（静态库）

## Submodule

```bash
git submodule add <url> pnx_tasks
```

## 对外 C 接口

`include/application_bootstrap.h` — 供 CubeMX 生成代码包含

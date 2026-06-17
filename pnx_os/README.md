# pnx_os

RTOS 抽象与消息总线（`namespace os`），ThreadX 后端 + OneMessage 引擎。

## 职责

- `os::init()` / 线程 / 信号量 / 内存池
- `os::create_topic` / `subscribe_topic` / `publish`
- 禁止上层直接包含 `tx_api.h`、`om.h`

## 依赖

- 集成仓提供的 `pnx_platform`（HAL/CMSIS/ThreadX 头路径）
- `pnx_configs`（`os_config.hpp`）

## CMake 目标

`pnx_os`（静态库）

## Submodule

```bash
git submodule add <url> pnx_os
```

## 目录

```
include/          对外 API（os.hpp）
src/              ThreadX 与消息封装
internal/msg_engine/   消息引擎实现（勿在上层引用）
```

# pnx_configs

板级配置头文件（无 `.cpp`），与 `pnx_embedded.ioc` 同步。

## 内容

| 文件 | 说明 |
|------|------|
| `bsp_board.hpp` | UART/CAN/PWM 等外设开关与引脚映射 |
| `os_config.hpp` | 消息池大小等 OS 参数 |
| `motor_layout.hpp` | 电机总线、ID、减速比 |

## 依赖

无（最底层配置，被 `pnx_os` / `pnx_bsp` / `pnx_modules` / `pnx_tasks` 引用）。

## 集成方式

作为 submodule 置于集成仓根目录 `pnx_configs/`：

```bash
git submodule add <url> pnx_configs
```

集成仓通过 `cmake/pnx_product.cmake` 设置 `PNX_CONFIGS_DIR` 并 `add_subdirectory(pnx_configs)`。

## 单独开发

本仓库仅头文件，无独立编译目标；修改后需在集成仓重新配置 CMake。

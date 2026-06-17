# pnx_embedded

STM32H723 集成固件仓：CubeMX 平台 + 产品代码 submodule。

## 仓库布局

```
pnx_embedded/                 # 本仓（平台 + 集成）
├── Core/ USBX/ Drivers/ ...  # CubeMX 生成，勿整体搬迁
├── cmake/                    # 工具链、pnx_platform、pnx_product
├── DSP/                      # CMSIS-DSP 预编译库
├── pnx_configs/              # submodule：板级配置
├── pnx_os/
├── pnx_libraries/
├── pnx_bsp/
├── pnx_devices/
├── pnx_modules/              # 含 pnx_usb
├── pnx_application/
└── pnx_tasks/
```

产品目录均以 `pnx_` 为前缀，便于拆分为独立 GitHub 仓库后以 submodule 集成。

## 克隆（submodule）

```bash
git clone --recurse-submodules <pnx_embedded-url>
cd pnx_embedded
# 若已克隆未带子模块：
git submodule update --init --recursive
```

当前 monorepo 阶段各 `pnx_*` 目录仍在同一仓库内；拆仓后按 `.gitmodules.example` 配置。

## 构建

```bash
cmake -S . -B build -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain.cmake \
  -DCMAKE_BUILD_TYPE=Debug
cmake --build build --target pnx_libs      # 仅产品静态库
cmake --build build --target pnx_embedded  # 完整固件
```

## 依赖关系（自底向上）

```
pnx_configs
pnx_os → pnx_libraries → pnx_bsp → pnx_devices → pnx_modules (+ pnx_usb)
  → pnx_application → pnx_tasks → pnx_embedded.elf
```

## 文档

- `MEMORY.md` — API 与目录约定
- `AGENTS.md` — 协作规范
- 各 `pnx_*/README.md` — 子模块说明

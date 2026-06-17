# MEMORY

## 架构概览

```
HAL (CubeMX) → pnx_bsp/ (namespace bsp) → 依赖 pnx_os/ (namespace os)
                ↑
pnx_tasks/ pnx_modules/ pnx_devices/ 同时使用 bsp + os
```

- **pnx_embedded.ioc**：CubeMX 板级配置来源
- **pnx_bsp/**：`namespace bsp` — CAN/UART 等硬件抽象，不暴露 HAL 句柄
- **pnx_os/**：`namespace os` — RTOS + `create_topic` / `subscribe_topic` / `publish`

产品目录以 `pnx_` 为前缀，各目录为独立 Git 仓库候选，由集成仓 `pnx_embedded` 以 submodule 引入（见根目录 `README.md`）。

启动顺序：`MX_*_Init()` → `os::init()` → `bsp::init()` → 创建线程。

## 根目录地图（为何看起来乱）

CubeMX 要求 `Core/`、`Drivers/` 等固定在工程根，和 `pnx_*` 产品目录平铺在一起。**日常开发只看 `pnx_*` 一列**；HAL/中间件只在改 `.ioc` 或查 USER CODE 时打开。

| 分组 | 目录 / 文件 | 谁维护 | 日常是否常开 |
|------|-------------|--------|--------------|
| **产品 submodule** | `pnx_configs/` `pnx_os/` `pnx_libraries/` `pnx_bsp/` `pnx_devices/` `pnx_modules/` `pnx_application/` `pnx_tasks/` | 各独立仓库 | 是 |
| **构建** | `cmake/` `CMakeLists.txt` `CMakePresets.json` | 你 | 偶尔 |
| **第三方算法库** | `DSP/`（`libCMSISDSP.a` + 头文件） | 预编译，少改 | 几乎否 |
| **MX 平台** | `Core/` `USBX/` `AZURE_RTOS/` `Drivers/` `Middlewares/` | CubeMX regen | 仅 USER CODE / 改板 |
| **MX 元数据** | `pnx_embedded.ioc` `startup_*.s` `STM32H723XG_FLASH.ld` | CubeMX | 改板时 |
| **生成物** | `build/` | CMake | 否（已 gitignore） |
| **脚本** | `scripts/` | 你 | 按需 |

工作区已配置 `.vscode/settings.json`：侧栏默认隐藏 `Drivers/`、`Middlewares/`、`build/` 等，需要时可在「文件 → 首选项」里取消排除。

```
根目录（逻辑视图，非物理搬迁）

  [产品]  pnx_configs  pnx_os  pnx_libraries  pnx_bsp  pnx_devices  pnx_modules  pnx_application  pnx_tasks
  [构建]  cmake  CMakeLists.txt
  [MX]    Core  USBX  AZURE_RTOS  Drivers  Middlewares  *.ioc  *.ld  startup
  [其他]  DSP  scripts  AGENTS.md  MEMORY.md
```

## API 入口

| 层 | 头文件 | 命名空间 |
|----|--------|----------|
| os | `pnx_os/include/os.hpp` | `os::` |
| bsp | `pnx_bsp/include/bsp.hpp` + 子模块头文件 | `bsp::` |

上层禁止：`tx_api.h`、`om.h`、`fdcan.h`、`huart1`。

### os 话题 API 映射

| 原 OneMessage | os |
|-----------|-----|
| `om_init()` | `os::init()` |
| `om_find_topic(name, UINT32_MAX)` | `os::find_topic(name)` |
| `om_subscribe(topic)` | `os::subscribe_topic(topic)` |
| `om_publish(...)` | `os::publish(topic, buf, size, opts)` |
| `om_suber_export(sub, buf, false)` | `os::subscriber_read(sub, buf)` |

### bsp 主要 API（`namespace bsp`）

| 模块 | 头文件 | 示例 |
|------|--------|------|
| 入口 | `pnx_bsp/include/bsp.hpp` | `bsp::init()` |
| CAN | `pnx_bsp/can/include/bsp_can.hpp` | `bsp::can_init` / `can_transmit` |
| UART | `pnx_bsp/usart/include/bsp_usart.hpp` | `bsp::usart_init<UartPort::Usart1>(...)` |
| SPI | `pnx_bsp/spi/include/bsp_spi.hpp` | `bsp::spi_transmit<SpiPort::Spi2>(...)` |
| PWM | `pnx_bsp/pwm/include/bsp_pwm.hpp` | `bsp::pwm_init<PwmInstance::Tim12_Ch2>()` |
| DWT | `pnx_bsp/dwt/include/bsp_dwt.hpp` | `bsp::dwt_init(192)` |
| ADC | `pnx_bsp/adc/include/bsp_adc.hpp` | `bsp::adc_init<AdcInstance::Adc1>()` |
| I2C | `pnx_bsp/iic/include/bsp_iic.hpp` | `bsp::i2c_init<I2cPort::I2c1>()`（需板级启用） |
| WS2812 | `pnx_bsp/ws2812/include/bsp_ws2812.hpp` | `bsp::ws2812_set_rgb(r,g,b)` |

约定：`*/include/*` 仅 `.h`/`.hpp`；`*/src/*` 仅 `.cpp`。

## 板级配置

- `pnx_configs/bsp_board.hpp` — 与 `pnx_embedded.ioc` 同步
- `pnx_configs/os_config.hpp` — ThreadX backend、消息池大小

## 目录结构

```
pnx_os/
  include/os.hpp
  src/os_rtos_threadx.cpp, os_msg.cpp
  internal/msg_engine/   # 私有消息引擎（原 OneMessage）
pnx_libraries/
  math/     numeric.hpp, matrix.hpp
  crc/      crc.hpp
  pid/      pid.hpp
  filter/   kalman_filter.hpp, frequency_filter.hpp
  tools/    slope.hpp
pnx_devices/
  motors/include/motor.hpp          # Actuator 统一接口 + Feedback
  motors/djimotors/                 # DjiMotor + Handler
  motors/lkmotors/                  # Lk8016, Lk8025 + Handler
  motors/dmmotors/                  # Dm4310, Dm8009p + Handler
  imu/                              # Imu 基类 + Bmi088
  led/                              # WS2812 指示灯
pnx_bsp/
  include/bsp.hpp
  can/, usart/, src/bsp.cpp
pnx_configs/
  bsp_board.hpp, os_config.hpp
pnx_modules/
  include/modules.hpp          # 仅聚合头文件，无 init 编排
  messages/, ahrs/, remoter/, referee/, ui/, usb/
```

代码风格：Google C++（`.clang-format`），枚举值不加 `k` 前缀；常量用 `k` 前缀（如 `numeric::kPi`）。

### libraries API 映射（原 Utils 层）

| 原 Utils | pnx_libraries |
|-----------|-----------|
| `Numeric::*` | `numeric::*`（snake_case） |
| `Matrix::*` | `matrix::*` |
| `Get_CRC16_Check_Sum` | `crc::get_crc16_checksum` |
| `PID` | `pid::Pid` |
| `Filter::KalmanFilter` | `filter::KalmanFilter` |
| `Filter::FIRFilter` | `filter::FirFilter` |
| `SLOPE` | `tools::Slope` |

## 构建验证

CMSIS-DSP 使用根目录 `DSP/libCMSISDSP.a` 与 `DSP/Include`（见 `cmake/pnx_cmsis_dsp.cmake`），与旧 reference 工程相同预编译库。

```bash
cmake -S . -B build -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain.cmake \
  -DCMAKE_BUILD_TYPE=Debug
cmake --build build --target pnx_libs
```

产物：`build/pnx_os/libpnx_os.a`、`build/pnx_libraries/libpnx_libraries.a`、`build/pnx_bsp/libpnx_bsp.a` 等（路径在 `build/pnx_<name>/`）

### modules 服务类（线程/话题/信号量在 init 内创建）

| 原 reference | 新模块 | 话题 | 说明 |
|--------------|--------|------|------|
| `ServiceIMU` | `modules::ahrs::Ahrs` | `ahrs` | IMU + 温控，角度 rad |
| `ServiceRemoter` (DR16) | `modules::remoter::Dr16Remoter` | `remoter` | UART5 默认，可配 `uart_port` |
| `ServiceRemoter` (VT03) | `modules::remoter::Vt03Remoter` | `remoter` | USART1 默认，可配 `uart_port` |
| `ServiceReferee` | `modules::referee::Referee` | `referee` | USART1 默认，可配 `uart_port` |
| `Module/UI` | `modules::ui::UI` | — | 客户端绘图，无独立线程 |

板型选择留给应用层：按需 `init` 对应模块，并通过 `Config` 传入 UART 等参数。

```cpp
#include "modules.hpp"

modules::ahrs::Ahrs::instance().init();
modules::remoter::Vt03Remoter::instance().init();  // 云台
// modules::remoter::Dr16Remoter::instance().init();  // 底盘
// modules::referee::Referee::instance().init();
```

### 电机统一接口（Actuator）

`devices::motor::Actuator` 的 **public 字段统一为 snake_case**，上层控制代码可写成模板，只替换电机类型即可在 DJI / LK / DM 之间切换：

| 字段 | 类型 | 说明 |
|------|------|------|
| `feedback.position_fdb` | `float` | 位置反馈 (rad) |
| `feedback.speed_fdb` | `float` | 速度反馈 (rad/s) |
| `feedback.torque_fdb` | `float` | 转矩反馈 |
| `feedback.current_fdb` | `float` | 电流反馈 |
| `feedback.temperature_fdb` | `float` | 温度反馈 |
| `speed_set` / `position_set` / `torque_set` | `float` | 设定值 |
| `current_set` | `int16_t` | 电流设定 |
| `kp` / `kd` | `float` | MIT 模式增益 |
| `control_mode` | `ActuatorMode` | 控制模式 |
| `motor_state` | `State` | 在线状态 |
| `max_current` | `uint16_t` | 电流限幅 |
| `offset` | `float` | 位置偏置 |

各具体型号在类上定义转矩相关常量（供 `Pendulum` / 云台模板直接使用）：

| 类型 | `kTorqueConstant` | `kTorqueToCurrent` | 说明 |
|------|-------------------|--------------------|------|
| `lk::Lk8016` | 0.02304 | 43.40 | 电流环 → 转矩 |
| `lk::Lk8025` | 0.00512 | 195.31 | 电流环 → 转矩 |
| `dm::Dm4310` / `Dm8009p` | 1.0 | — | MIT 直接转矩 |
| `dji::DjiMotor` | 0 | — | 电流控制，无转矩换算 |

```cpp
#include "motor.hpp"
#include "lk8016.hpp"
#include "dm4310.hpp"

template <typename HipType, typename WheelType>
class Pendulum {
  HipType* joint1_;
  WheelType* wheel_;
 public:
  void solve() {
    float pos = joint1_->feedback.position_fdb;
    float vel = joint1_->feedback.speed_fdb;
    joint1_->torque_set = /* ... */;
    wheel_->current_set = static_cast<int16_t>(tw * WheelType::kTorqueToCurrent);
  }
  void relax() {
    joint1_->relax();
    wheel_->relax();
  }
};

devices::motor::Config cfg{
    .bus = bsp::CanBus::Bus1,
    .can_type = bsp::CanType::FD,
    .can_id = 0x01,
};
devices::motor::dm::Dm4310 yaw(cfg);
devices::motor::dm::DmMotorHandler::instance().register_motor(&yaw);
```

辅助：`Actuator::relax()` 清零设定与增益；`is_actuator_v<T>` 编译期约束；`ActuatorTraits<T>` 提供泛型转矩常数访问（默认可用 `T::kTorqueConstant`）。

各 Handler 在 `register_motor` 时按电机的 `can_type` 初始化对应 `bsp::CanBus`，并通过 `bsp::can_register_rx_callback` 分发反馈。

## 进度

- [x] `pnx_devices/` 电机 Actuator 接口（模板可切换 DJI/LK/DM + 转矩常数）
- [x] `.clang-format`（Google 风格）
- [x] `pnx_os` / `pnx_libraries` / `pnx_bsp` 静态库编译通过
- [x] `pnx_modules/` ahrs / remoter / referee / ui 服务类迁移
- [x] `pnx_modules` 静态库编译通过
- [ ] `pnx_tasks` / `pnx_modules` 业务编排迁移

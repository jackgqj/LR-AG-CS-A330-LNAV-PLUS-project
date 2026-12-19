# A333 NAV+

[中文](#中文) · [English](#english)

---

## 中文

面向 X-Plane 12 **Calibra / AG / LR A330-200** 的原生 XPLM 插件，提供 LNAV / VNAV 横向与垂直引导。

### 特性

- 复用 757LVNAVPlus 的引导引擎（`lvnv::Guidance`，位于 `cpp/vendor/lvnv`），A330 侧只做 I/O。
- 右座 MCDU（FMS2）FPLN 页面读取 + 自动翻页扫描，航路由页面重建。
- 以 A330 GPS CDI（航向 / 距离 / 横差）作为横向源。
- FD 坡度覆盖（`flight_director_roll` + `override_flightdir_roll`），尾舵配平协调。
- 航段跟踪、DIR、HOLD 交接、RF 弧段。
- 日志：`<X-Plane>/Output/A333NavPlus.log`。

当前版本：`1.0.11-cpp`。

### 使用方式

1. 把发行包里的 `A333NavPlus` 文件夹整个放进机模的 `plugins` 目录，启动 X-Plane。
2. 菜单 **A333 Nav+**：
   - `Status window`：打开 / 关闭状态窗口（显示航路、航段与引导状态）。
   - `Write status to log`：把当前状态写进日志。
   - `Force GPS CDI`：强制使用 GPS CDI 作为横向源（开关）。
   - `Plugin: ENABLED`：插件总开关。
3. 横向引导通过 FD 坡度覆盖输出，AP 跟随 FD 时飞机按插件的引导飞；尾舵配平做转弯协调。

### OFFSET（实验性质）

> **实验性质，行为仍在调整，使用前请自行验证。** 已知问题：飞机稳定在偏移线上时，ND 上的横差读数可能与设定值差 0.2~0.3 NM；切入后横差可能来回摆动；FMS 不知道这段偏移，切点由插件自己推进，可能与 FMS 的航点判定不同步。

在状态窗口里用键盘输入：

| 字段 | 输入 | 说明 |
| --- | --- | --- |
| 距离 | 数值，如 `2` | 单位 NM |
| 方向 | `L` / `R` | 相对原航线向左 / 向右 |
| 终点 | 航点识别码，如 `DPX` | 留空则一直偏到航路末端 |
| 拦截角 | 角度，如 `45` | 切入与归航使用 |

- 起点固定为 **PPOS**（飞机当前位置），不可输入。
- `Tab` 切换字段，`Enter` 提交，`Esc` 取消，`Delete` 清除。
- 提交后：按拦截角从当前位置切入到偏移线，之后与原航线保持平行；过了终点的前一个航点之后才按拦截角归航到终点航点。

### 目录

| 路径 | 内容 |
| --- | --- |
| `cpp/src` | 插件源码（`a333_plugin.cpp` 为 XPLM 外壳，`lnav.cpp` / `vnav.cpp` 为引导，`offset*.h` 为航路平移几何） |
| `cpp/tests` | 宿主单元测试（`vnav_test.cpp`，不依赖 XPLM） |
| `cpp/vendor/lvnv` | 757LVNAVPlus 引导引擎 |
| `tools` | 部署与分析脚本 |

### 构建与测试

需要 CMake 和 C++ 编译器（Windows 下用 Visual Studio / MSVC）。

```powershell
cmake -S cpp -B cpp/build
cmake --build cpp/build
ctest --test-dir cpp/build
```

产物：`cpp/build/dist/64/win.xpl`。

### 安装

```
<X-Plane 12>/Aircraft/Calibra A330-200/plugins/A333NavPlus/64/win.xpl
```

部署到本机（**先关闭 X-Plane**）：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools\deploy-cpp.ps1
```

### 许可

[MIT](LICENSE)。Copyright (c) 2026 JACKGQJ。

转载、修改、再发行时**必须保留作者署名与本许可声明**。

---

## English

A native XPLM plugin for the **Calibra / AG / LR A330-200** in X-Plane 12, providing LNAV / VNAV lateral and vertical guidance.

### Features

- Reuses the 757LVNAVPlus guidance engine (`lvnv::Guidance`, in `cpp/vendor/lvnv`) unchanged; the A330 side only does I/O.
- Reads the right-hand MCDU (FMS2) FPLN pages with an automatic page scan and rebuilds the route from them.
- Uses the A330 GPS CDI (course / distance / cross-track) as the lateral source.
- FD roll override (`flight_director_roll` + `override_flightdir_roll`) and rudder trim turn coordination.
- Leg tracking, DIR, HOLD handover, RF arcs.
- Log: `<X-Plane>/Output/A333NavPlus.log`.

Current version: `1.0.11-cpp`.

### Usage

1. Copy the whole `A333NavPlus` folder from the release package into the aircraft's `plugins` directory and start X-Plane.
2. Menu **A333 Nav+**:
   - `Status window` — open / close the status window (route, leg and guidance state).
   - `Write status to log` — dump the current state to the log.
   - `Force GPS CDI` — force the GPS CDI as the lateral source (toggle).
   - `Plugin: ENABLED` — master switch.
3. Lateral guidance is output through the FD roll override, so the aircraft follows the plugin's guidance while the AP follows the FD; rudder trim provides turn coordination.

### OFFSET (experimental)

> **Experimental — the behaviour is still being tuned, verify it yourself before relying on it.** Known issues: once established on the offset line the ND cross-track readout may differ from the selected distance by 0.2–0.3 NM; the cross-track may oscillate after the intercept; the FMS is unaware of the offset, so waypoint sequencing is advanced by the plugin and may not match the FMS.

Keyboard entry in the status window:

| Field | Input | Notes |
| --- | --- | --- |
| Distance | number, e.g. `2` | NM |
| Side | `L` / `R` | left / right of the original route |
| End | waypoint ident, e.g. `DPX` | leave empty to offset to the end of the route |
| Intercept angle | degrees, e.g. `45` | used for the intercept and the rejoin |

- The start is always **PPOS** (the aircraft's present position) and cannot be entered.
- `Tab` switches fields, `Enter` commits, `Esc` cancels, `Delete` clears.
- After committing: the aircraft intercepts the offset line from its present position at the intercept angle and then flies parallel to the original route; the rejoin to the end waypoint only starts after passing the waypoint that precedes it.

### Layout

| Path | Contents |
| --- | --- |
| `cpp/src` | Plugin sources (`a333_plugin.cpp` is the XPLM shell, `lnav.cpp` / `vnav.cpp` the guidance, `offset*.h` the offset geometry) |
| `cpp/tests` | Host unit tests (`vnav_test.cpp`, no XPLM dependency) |
| `cpp/vendor/lvnv` | 757LVNAVPlus guidance engine |
| `tools` | Deploy and analysis scripts |

### Build and test

Requires CMake and a C++ compiler (Visual Studio / MSVC on Windows).

```powershell
cmake -S cpp -B cpp/build
cmake --build cpp/build
ctest --test-dir cpp/build
```

Output: `cpp/build/dist/64/win.xpl`.

### Install

```
<X-Plane 12>/Aircraft/Calibra A330-200/plugins/A333NavPlus/64/win.xpl
```

Deploy to the local machine (**close X-Plane first**):

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools\deploy-cpp.ps1
```

### License

[MIT](LICENSE). Copyright (c) 2026 JACKGQJ.

Redistribution and modification **must retain the author attribution and this license notice**.

# A330 NAV+

[中文](#中文) · [English](#english)

---

## 中文

面向 X-Plane 12 **Calibra / AG / LR A330-200** 的原生 XPLM 插件，提供 LNAV / VNAV 横向与垂直引导。

### 特性

- 内置 A330 横向/垂直引导引擎（`lvnv::Guidance`，位于 `cpp/vendor/lvnv`），由插件直接驱动 FD 坡度与尾舵协调。
- 右座 MCDU（FMS2）FPLN 页面读取 + 自动翻页扫描，航路由页面重建。
- 以 A330 GPS CDI（航向 / 距离 / 横差）作为横向源。
- FD 坡度覆盖（`flight_director_roll` + `override_flightdir_roll`），尾舵配平协调。
- 航段跟踪、DIR、HOLD 交接、RF 弧段。
- 日志：`<X-Plane>/Output/A333NavPlus.log`。

当前版本：`1.0.19-cpp`。

### 使用方式

1. 把发行包里的 `A333NavPlus` 文件夹整个放进机模的 `plugins` 目录，启动 X-Plane。
2. 菜单 **A330 Nav+**：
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

### FAQ：航迹与 ND、常见操纵、OFFSET

#### 为什么航迹和 ND 上的航路线不一致？

先分清两样东西：**ND 上的品红/绿色航路线是 FMS 的计划路径，不是飞机已经飞过的轨迹**；回放/地图上的轨迹线是过去的位置。两者性质不同，只在稳定直线上才应基本重合。

插件不是照着 ND 像素飞：它读取右座 MCDU 的 FPLN 页面，用导航数据库坐标重建航路，再由自己的 A330 坡度律和转弯几何输出 FD 坡度。以下情况短时不完全重合是正常的：

- **过角点/转弯期间**：FMS 会在到达航点前提前切换 CDI 航向（有时距离还暂时指向旧点）。插件可能先保持当前飞行的角弧，等转弯和改出完成后才切到下一段。此时 `Status window`/日志的 `cur` 可能与 FMS 的 `gc` 不同，`L` 行的 `rx` 也可能与 ND 上显示的 FMS 横差不同——一个是插件自己航段的横差，一个是 FMS 当前段的横差。转完后应回到新段并重新接近航线。
- **普通 fly-by 的转弯弧**：插件按 A330 的坡度计划（转弯半径下限 1 NM，坡度上限 25°）计算提前转弯和改出。X-Plane 原生 FMS 在 ND 上画的弧半径可能不同，所以转弯中飞机图标可能在品红线内侧或外侧一点，出弯后应稳定到出航向上。低地速大转角还会提前减坡度，不要把它当成不跟线。
- **HOLD 移交期间**：进入/离开 HOLD 的交接由飞机原生 LNAV 飞，插件会主动让出横向控制（日志 `HOLD handover … native LNAV`）；等 HOLD 后的航段被识别再从 native 取回。这段时间由原生 FMS 控制，当然应以 ND 为准。
- **开启了 OFFSET**：插件飞的是偏移后的航路，FMS/ND 仍显示原航路，这是设计行为，见下面 OFFSET 条目。
- **飞机机头与航迹不同**：侧风下需要偏流修正，`heading` 与 `track/course` 本来就不相等。判断是否跟线看飞机图标和实际轨迹相对航线的位置，不要只拿机头指向和航线比较。
- **右座 FMS2 不在 FPLN 页或页面没扫全**：插件只知道它读到的航路。正常飞行请让右座 MCDU 保持在 FPLN 页面，并确认状态中活动点/下一段与 FMS 一致。若右座离开 FPLN 超过约半秒，插件会主动释放横向控制、由 native LNAV 暂时接管（不再拿旧路书硬飞）；回到 FPLN 后会先重新完整扫描，再恢复插件控制。

**什么时候才算异常？** 稳定直线段上仍长期明显偏离、活动点/下一段与 FMS 不一致、或方向相反。先在状态/日志看 `src`：正常应是 `ROUTE`；`src=ROUTE HOLD` 表示路书暂时不可用、插件在保持上一份有效航路；`LNAV hold: no route` 表示插件已退出、由 native LNAV 接管。偶发一两帧/一个转弯的差异通常等改出；持续保持旧航路或明显错误转向时，**先断开 AP 或关闭菜单 `Plugin: ENABLED` 改由原生系统/人工接管**，再保留日志中出问题前后数秒的 `L`、`S` 和 `E` 行（`track advance`、`track next nav refresh`、`route hold`、`BK merge` 等）排查，不要反复用 DIR 去“撞”一个暂时不一致的图线。

#### 常见操纵问题

- **自动驾驶不跟插件走**：插件只写 FD 滚转覆盖和方向舵配平，本身不是自动驾驶/FMC。需要 AP 已接通并跟随 FD 的 NAV 方式；AP 在 HDG/TRK 或人工操纵时飞机不会按插件飞。插件不控制油门、俯仰配平、起落架、襟翼或 MCP，LNAV 与 VNAV 也是分开的。
- **改了航路但活动点没变**：DIR/HOLD/进场程序选择都在 FMS 上正常输入，插件只从右座 MCDU 的 FPLN 页读取；输入后等一次页面扫描，并在状态窗口确认活动点已经更新。不要让右座 MCDU 离开 FPLN 页（左座 FMS 不参与本插件的航路读取）。FMS 返回 `FROM`/空白等中间态时，插件可能需要等下一次稳定扫描。
- **按 DIR 或 HOLD 的时机**：HOLD 交接期间由 native LNAV 飞，插件释放控制；HOLD 后自动驾驶正常沿后段航路飞且航向/距离满足条件，插件会重新接管。HOLD 中打 DIR 属 FMS 正常操作，插件会读 DIR 标记并让 native 执行。**不要把 DIR 当“让飞机回到 ND 线”的常规工具**，尤其是正在转弯、FMS 已经提前排序的那几秒。
- **转弯比预想的大/小、坡度不够**：这是按计划半径和坡度上限（25°）飞的客机转弯，不是追踪前机/战斗机。当前普通 fly-by 最小计划半径 **1 NM**：低速时半径会被限制在 1 NM 以上、计划坡度相应减小，因此转弯会比紧贴 ND 弧看起来更宽；RF 固定程序弧按航图半径，不受这个下限影响。进近转弯也与地速有关；若要更紧的转弯，应从速度计划和提前量上留余量，而不是在 AP 接通时人工反打操纵或反复改 DIR。
- **为什么有时它自己松开了（LNAV release）/不参与**：进入 HOLD 时的 `HOLD handover` 是设计内的主动移交；`LNAV hold: no route` 表示路书无法重建、CDI 自动回退已禁用，插件主动让 native 接管。菜单 `Plugin: ENABLED` 关闭也会退出插件控制。
- **Force GPS CDI 能不能常开**：不能当正常模式。它只是诊断/应急开关，会绕过正常的路书跟踪逻辑而直接按 CDI 偏航飞；日常飞行保持关闭，只有在明确需要按 GPS CDI 交联时才打开。
- **出问题时怎么做**：任何突然大坡度、错误方向或活动点明显不对，先确保安全接管（断开 AP 或关闭 `Plugin: ENABLED` 让原生 LNAV/人工飞），再保存 `<X-Plane>/Output/A333NavPlus.log`。日志开头有 build 版本，排查时请一并附上，便于确认实际加载的是哪一版。

#### OFFSET 的常见问题

OFFSET 仍是**实验功能**，不是 FMS 的原生偏移程序。它只平移插件自己使用的横向航路；**FMS 和 ND 不知道这段偏移**，原航线和 FMS 的距离/横差读数仍按原航路算。因此在 OFFSET 生效时：

- ND 仍显示原品红线、飞机图标会出现在原航路一侧，这是预期现象；**不要用 ND/FMS 横差来判断插件是否偏了**，应看插件状态窗口或日志的偏移后航路信息。FMS 的 CDI/原生 LNAV 也不能用来独立执行这段偏移。
- 已知限制（还没有完全消除）：稳定在偏移线上时，ND 上横差读数可能与设定距离差 **0.2~0.3 NM**；切入后横差可能来回摆动；FMS 不知道偏移，切点由插件推进，可能与 FMS 的航点判定不同步。这些是实验行为的一部分，重要进近不要依赖 OFFSET 的精度。
- 仅改变横向（水平）航路；FMS 的垂直约束/VNAV 计划、原始 F-PLN 不被修改。它不替代 FMS 的 OFFSET/INTC 程序，航路点数据库里的程序也不变。
- 起点固定是提交时的 **PPOS**，不能从某个未来航点起偏；终点留空会一直偏到航路末端；填了终点则要过了终点前一个航点才开始按拦截角归航。在距离终点很近、急弯或最后进近阶段启用，会压缩可用的截获/归航距离。
- 用状态窗口的 `Tab` 选字段、输入、`Enter` 提交；`Delete` 清除 OFFSET 回到原航路，`Esc` 取消输入。清除或改动航路后要等下一次稳定扫描再判断状态。航路修改、换 STAR/进近或 FMS 大范围重算时，建议先清除 OFFSET，回到正常原航路模式；若飞机不按预期飞，先断开 AP 或关闭插件，用原生方式接管。

### 目录

| 路径 | 内容 |
| --- | --- |
| `cpp/src` | 插件源码（`a333_plugin.cpp` 为 XPLM 外壳，`lnav.cpp` / `vnav.cpp` 为引导，`offset*.h` 为航路平移几何） |
| `cpp/tests` | 宿主单元测试（`vnav_test.cpp`，不依赖 XPLM） |
| `cpp/vendor/lvnv` | 横向/垂直引导引擎（`lvnv::Guidance`） |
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

- Built-in A330 lateral/vertical guidance engine (`lvnv::Guidance`, in `cpp/vendor/lvnv`); the plugin drives the FD roll and rudder trim directly.
- Reads the right-hand MCDU (FMS2) FPLN pages with an automatic page scan and rebuilds the route from them.
- Uses the A330 GPS CDI (course / distance / cross-track) as the lateral source.
- FD roll override (`flight_director_roll` + `override_flightdir_roll`) and rudder trim turn coordination.
- Leg tracking, DIR, HOLD handover, RF arcs.
- Log: `<X-Plane>/Output/A333NavPlus.log`.

Current version: `1.0.19-cpp`.

### Usage

1. Copy the whole `A333NavPlus` folder from the release package into the aircraft's `plugins` directory and start X-Plane.
2. Menu **A330 Nav+**:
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

### FAQ: track vs ND, common handling issues, OFFSET

#### Why does the aircraft track differ from the route drawn on the ND?

Separate two things first: **the magenta/green ND route is the FMS planned path, not the aircraft's flown trail**. A replay/map trail is past positions. They should only closely overlap on stable straight legs.

The plugin does not steer by copying ND pixels. It reads the right-hand MCDU FPLN pages, rebuilds the route from navigation-database coordinates and outputs FD roll using its own A330 bank law and turn geometry. Brief differences are normal in these cases:

- **Around a corner/turn**: the FMS sequences the CDI to the next course before reaching the fix (sometimes its distance still briefly refers to the old fix). The plugin may keep flying the current corner arc until the turn/roll-out is complete. `cur` in the status window/log can then differ from the FMS `gc`, and the `L`-line `rx` can differ from the FMS cross-track shown on the ND — one is against the plugin's own leg, the other against the FMS's current leg. After the turn it should settle on the new leg and close onto the route.
- **Ordinary fly-by arcs**: the plugin computes turn anticipation and roll-out using the A330 bank plan (planned radius floor 1 NM, bank limit 25°). The native X-Plane FMS may draw a different arc radius on its ND, so the aircraft symbol can sit slightly inside or outside the magenta line during the turn and should settle on the outbound course afterwards. Large low-speed corners also begin unloading bank earlier; that is not a tracking failure.
- **HOLD handover**: entering/leaving HOLD is flown by the aircraft's native LNAV. The plugin deliberately hands lateral control over (`HOLD handover … native LNAV`) and takes it back only after the post-hold leg is recognised. During that period the native FMS is flying and the ND is the authority.
- **OFFSET active**: the plugin flies the shifted path while the FMS/ND keeps showing the original route — by design; see the OFFSET FAQ below.
- **Heading is not track**: in a crosswind the nose (`heading`) is crabbed against the course. Judge tracking by the aircraft symbol/trail relative to the route, not just by where the nose points.
- **Right-seat FMS2 is not on FPLN, or the page was not fully scanned**: the plugin only knows the route it could read. Keep the right-hand MCDU on its FPLN pages in normal flight and confirm that the active/next waypoint matches the FMS. If the right seat stays away from FPLN for more than about half a second, the plugin releases lateral control so native LNAV temporarily takes over instead of flying a stale book; on returning to FPLN it completes a fresh scan before re-engaging.

**When is it abnormal?** Persistent visible deviation on a stable straight leg, an active/next waypoint disagreeing with the FMS, or steering the wrong way. Check `src` in the status window/log first: normal is `ROUTE`; `src=ROUTE HOLD` means the route book is temporarily unusable and the plugin is keeping the last valid route; `LNAV hold: no route` means the plugin has handed back to native LNAV. A brief difference for one turn normally resolves during roll-out. If it stays on the old route or turns clearly the wrong way, **disconnect the AP or switch off `Plugin: ENABLED` in the menu so the native system/manual control takes over**, then preserve the log: the `L`, `S` and `E` lines for a few seconds around the event (`track advance`, `track next nav refresh`, `route hold`, `BK merge`, etc.). Do not keep pressing DIR simply to chase a momentarily different drawing.

#### Common handling issues

- **The autopilot does not follow the plugin**: the plugin only writes the FD roll override and rudder trim; it is not an autopilot or FMC. The AP must be engaged and following the FD in a NAV mode. In HDG/TRK or manual flight the aircraft will not follow the plugin. It does not control throttles, pitch trim, gear, flaps or the MCP; LNAV and VNAV are separate.
- **I changed the route but ACTIVE did not**: enter DIR/HOLD/STAR selections through the FMS normally. The plugin only reads the right-hand MCDU's FPLN pages; wait for a page scan and confirm the active waypoint changed in the status window. Do not leave the right-hand MCDU on another page (the left FMS is not read by the plugin). Transient FMS states such as `FROM`/blank may require waiting for the next stable scan.
- **When to press DIR or use HOLD**: during a HOLD the native LNAV has control and the plugin is released. Once the aircraft is on a normal post-hold leg and course/distance conditions are met, the plugin resumes. A DIR inside HOLD is a normal FMS operation; the plugin reads the DIR marker and lets the native autopilot execute it. **Do not use DIR as the routine way to make the aircraft "return to the ND line"**, especially during a turn in the seconds after the FMS has already sequenced.
- **Turn is wider/tighter or bank seems low**: this is an airliner turn flown to planned radius and a 25° bank limit, not a fighter chasing the preceding aircraft. The ordinary fly-by **minimum planned radius is 1 NM**: at low speed the radius is limited to at least 1 NM and planned bank is reduced accordingly, so the turn can look wider than the arc drawn by the FMS. RF fixed procedure arcs use their charted radius and are not affected by this floor. Arrival turns also depend on ground speed; plan speed and anticipation accordingly instead of fighting the AP with manual roll or repeatedly pressing DIR while AP is engaged.
- **Why does it sometimes release (LNAV release) / not participate?** `HOLD handover` on entering a hold is a deliberate designed handover; `LNAV hold: no route` means the route book could not be rebuilt and automatic CDI fallback is disabled, so the plugin yields to native LNAV. Turning `Plugin: ENABLED` off also exits plugin control.
- **Can Force GPS CDI stay on?** Not as a normal mode. It is a diagnostic/emergency switch that bypasses normal route tracking and steers directly from CDI cross-track. Leave it off in routine flight; only enable it when you explicitly want GPS-CDI lateral coupling.
- **What to do when something is wrong**: for any sudden bank, wrong direction or clearly wrong active waypoint, ensure safe takeover first (disconnect AP, or turn off `Plugin: ENABLED` to return to native LNAV/manual), then save `<X-Plane>/Output/A333NavPlus.log`. Its first line gives the loaded build; attach it so the actual build can be identified.

#### OFFSET FAQ

OFFSET is still **experimental** and is not an FMS-native offset procedure. It shifts only the plugin's own lateral route; **the FMS and ND do not know about the offset** and their distance/cross-track readings still refer to the original route. While OFFSET is active:

- The ND still draws the original magenta route and the aircraft symbol appears beside it. That is expected. **Do not use the ND/FMS cross-track to judge the plugin's offset tracking**; read the plugin status window/log for the shifted route. The FMS CDI or native LNAV cannot be used to fly this offset independently.
- Known limitations (not fully eliminated): while established on the offset line the ND cross-track readout can differ from the selected distance by **0.2–0.3 NM**; cross-track may oscillate after the intercept; the FMS is unaware of the offset, so the plugin advances the sequencing point and it may not match the FMS's waypoint decisions. These are part of the experimental behaviour; do not rely on OFFSET precision for an important approach.
- It changes the lateral route only; the FMS vertical constraints/VNAV plan and the original F-PLN are not modified. It does not replace an FMS OFFSET/INTC procedure and does not alter procedure geometry in the database.
- The start is always **PPOS** at commit time and cannot be set at a future waypoint. An empty end offsets to the end of the route; with an end waypoint, rejoin at the intercept angle begins only after passing the waypoint before the end. Near the end waypoint, tight turns or on final approach the distance available for intercept/rejoin is short.
- Use `Tab` in the status window to select a field, type, `Enter` to commit; `Delete` clears OFFSET and returns to the original route, `Esc` cancels entry. After clearing or editing the route, wait for the next stable scan before judging the status. When editing the route, changing STAR/approach or after a major FMS recomputation, clear OFFSET first and return to normal route guidance. If the aircraft is not flying as expected, first disconnect the AP or disable the plugin and take over natively.

### Layout

| Path | Contents |
| --- | --- |
| `cpp/src` | Plugin sources (`a333_plugin.cpp` is the XPLM shell, `lnav.cpp` / `vnav.cpp` the guidance, `offset*.h` the offset geometry) |
| `cpp/tests` | Host unit tests (`vnav_test.cpp`, no XPLM dependency) |
| `cpp/vendor/lvnv` | Lateral/vertical guidance engine (`lvnv::Guidance`) |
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

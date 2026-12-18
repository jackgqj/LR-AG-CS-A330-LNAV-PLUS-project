# A333 NAV+

面向 X-Plane 12 **Calibra / AG / LR A330-200** 的原生 XPLM 插件，提供 LNAV / VNAV 横向与垂直引导。

- 复用 757LVNAVPlus 的引导引擎（`lvnv::Guidance`，位于 `cpp/vendor/lvnv`），A330 侧只做 I/O。
- 右座 MCDU（FMS2）FPLN 页面读取 + 自动翻页扫描，航路由页面重建。
- 以 A330 GPS CDI（航向 / 距离 / 横差）作为横向源。
- FD 坡度覆盖（`flight_director_roll` + `override_flightdir_roll`），尾舵配平协调。
- 航段跟踪、DIR、HOLD 交接、RF 弧段。
- 状态窗口：键盘输入 OFFSET（距离 / 方向 / 拦截角 / 终点；起点固定为 PPOS），Enter 提交、Esc 取消、Delete 清除。
- 日志：`<X-Plane>/Output/A333NavPlus.log`。

当前版本：`1.0-cpp`。

## 目录

| 路径 | 内容 |
| --- | --- |
| `cpp/src` | 插件源码（`a333_plugin.cpp` 为 XPLM 外壳，`lnav.cpp` / `vnav.cpp` 为引导，`offset*.h` 为航路平移几何） |
| `cpp/tests` | 宿主单元测试（`vnav_test.cpp`，不依赖 XPLM） |
| `cpp/vendor/lvnv` | 757LVNAVPlus 引导引擎 |
| `tools` | 部署与分析脚本 |

## 构建与测试

需要 CMake 和 C++ 编译器（Windows 下用 Visual Studio / MSVC）。

```powershell
cmake -S cpp -B cpp/build
cmake --build cpp/build
ctest --test-dir cpp/build
```

产物：`cpp/build/dist/64/win.xpl`。

## 安装

把发行包里的 `A333NavPlus` 文件夹整个放进机模的 `plugins` 目录：

```
<X-Plane 12>/Aircraft/Calibra A330-200/plugins/A333NavPlus/64/win.xpl
```

部署到本机（**先关闭 X-Plane**）：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File tools\deploy-cpp.ps1
```

## 许可

[MIT](LICENSE)。Copyright (c) 2026 JACKGQJ。

转载、修改、再发行时**必须保留作者署名与本许可声明**。

# aimSAT — 卫星通信工程计算工具

> 卫星通信工程师的移动端计算手册：对星 / 对地测量、链路预算、视距传播、天线增益、频率变换、信噪比换算等 12 个常用工程计算模块，开箱即用，支持离线运行。

- **当前版本**：V5.0
- **作者**：LiML
- **运行形态**：纯前端 Web 应用（无框架、无构建步骤），可直接被 Apache Cordova 打包为 Android App

---
<img width="1120" height="1337" alt="PixPin_2026-12-31_17-42-17" src="https://github.com/user-attachments/assets/18c5eab3-1e8b-467c-87c2-7e7a8001bdb8" />

## 功能特性

- **12 个工程计算模块**：覆盖卫星通信链路设计与现场施工测算的主要场景，参数实时联动计算。
- **双模式传播模型**：链路预算支持自由空间损耗与 Okumura-Hata 经验模型（大城市 / 中小城市 / 郊区 / 农村）。
- **中英双语**：内置 i18n 字典，设置面板一键切换中文 / English。
- **暗色 / 亮色主题**：适配室内外不同光照环境，适合施工现场使用。
- **GPS 定位**：对星 / 对地测量支持一键读取当前经纬度。
- **参数自动保存**：输入值、当前模块、语言与主题均持久化到 `localStorage`，重启不丢失。
- **移动端优先**：底部 Tab + 侧边抽屉导航，适配安全区域，支持震动反馈。
- **输入校验**：非法 / 越界输入即时高亮提示，避免错误计算。
- **离线可用**：所有计算与示意图均在本地，不依赖任何网络服务。

---

## 功能模块一览

| # | 模块 | 主要输入 | 主要输出 / 计算内容 |
|---|------|----------|----------------------|
| 0 | 轨道速查 | — | LEO/MEO/GEO/HEO 高度、周期、覆盖与用途对照；轨道速度、周期公式 |
| 1 | 射频速查 | — | VHF~Ka 波段频率 / 波长 / 用途对照；自由空间损耗公式 |
| 2 | 视距传播 | 两段距离 d1、d2，频率 | 第一菲涅尔区半径、最大菲涅尔区半径 |
| 3 | 天线架高 | 收发天线高度、折射因子、频率 | 极限通视距离、菲涅尔通视距离、净空点距离与高度 |
| 4 | 对地测量 | 观察者与目标经纬高 | 仰角、方位角、球面距离、直线距离、传输时延、通视状态 |
| 5 | 对星测量 | 站点与卫星经纬高（GEO 35786 km） | 仰角、方位角、星地距离、极化角、往返时延、卫星状态 |
| 6 | 链路预算 | 发射功率、增益、损耗、距离、频率、接收 G/T、噪声温度、带宽等 | EIRP、路径衰减、接收功率、噪声功率、G/T、SNR |
| 7 | 上下频率变换 | 发射 / 接收频率、BUC / LNB 本振、星转差 | BUC 输出频率、LNB 输入频率，支持发送→接收 / 接收→发送双向计算 |
| 8 | 天线增益 | 频率、口径、效率、噪声温度 | 抛物面天线增益、G/T、有效孔径、3dB 与第一零点波束宽度、噪声 PSD |
| 9 | 信噪比换算 | 调制阶数 M、码率、带宽、C/N、SNR、Es/No、Eb/No | (C+N)/N、SNR、Es/No、Eb/No₁、Eb/No₂、EVM（% 与 dB）联动换算 |
| 10 | 经纬度坐标变换 | 十进制 / 度分秒、BLH / XYZ | 度分秒 ↔ 十进制、大地坐标 (L,B,H) ↔ 空间直角坐标 (X,Y,Z) |
| 11 | 近圆轨道多普勒 | 轨道高度、地面纬度、频率、顺行 / 逆行 | 轨道速度、轨道周期、最大多普勒频移 |

---

## 快速开始

### 浏览器直接运行

项目无任何构建依赖，直接用浏览器打开根目录的 `index.html` 即可使用。

> **提示**：`file://` 协议或非 HTTPS 的 `http://` 页面属于非安全上下文，浏览器会禁用定位功能。若需使用 GPS 定位，请通过 `https://` 或 `http://localhost` 访问，或使用 Cordova 打包为 App。

可选的本地静态服务器：

```bash
# 任选其一
npx serve .
python -m http.server 8080
```

然后访问 `http://localhost:8080`。

### 运行单元测试

打开 `test/index.html`（建议通过本地 HTTP 服务访问），页面会调用 `js/aimsat.js` 的计算函数，对照原始 C++ 代码（`aimSat.cpp` / `aimSat.h`）逐项验证并展示通过情况：

```text
http://localhost:8080/test/index.html
```

### 打包为 Android App（Cordova）

本目录 `www/` 即标准 Cordova 工程的 Web 资源目录。在 Cordova 项目根目录放置本目录内容后：

```bash
cordova platform add android
cordova build android
```

`config.xml` 中的关键配置：

| 配置 | 值 | 说明 |
|------|----|------|
| `android-minSdkVersion` | 26 | 最低 Android 8.0 |
| `android-targetSdkVersion` / `compileSdkVersion` | 36 | 目标 / 编译 SDK |
| `android-abi-list` | `arm64-v8a` | 仅打包 64 位 ARM |
| 权限 | `ACCESS_FINE_LOCATION`、`ACCESS_COARSE_LOCATION` | GPS 定位 |
| 插件 | `cordova-plugin-geolocation`、`cordova-plugin-vibration` | 定位与震动反馈 |
| 状态栏 | 背景 `#0a1628`、浅色文字 | 与暗色主题一致 |

---

## 目录结构

```text
www/
├── index.html          # 单页应用入口：12 个模块的视图、导航、设置与关于弹窗
├── config.xml          # Cordova 应用配置（权限、插件、SDK 版本、状态栏等）
├── css/
│   └── style.css       # 全局样式与暗色 / 亮色主题变量（[data-theme]）
├── js/
│   └── aimsat.js       # 全部计算逻辑、i18n 字典、设置持久化、GPS 与交互（aimSAT 命名空间）
├── res/                # 示意图资源与 Android 图标（icon/、android/）
├── test/
│   └── index.html      # 对照原始 C++ 实现的单元测试页
└── README.md
```

### 代码组织

`js/aimsat.js` 使用 IIFE 暴露全局对象 `aimSAT`，所有计算函数以 `aimSAT.xxx()` 形式挂载到页面事件上，主要入口：

- 计算：`calcFresnel`、`calcAntennaHeight`、`calcEarthMeasure`、`calcSatellite`、`calcLinkBudget`、`calcFreqSendToRecv` / `calcFreqRecvToSend`、`calcAntennaGain`、`updateSNRChain`、`calcDegreeToDMS` / `calcDMSToDegree`、`calcBLHtoXYZ` / `calcXYZtoBLH`、`calcDoppler`
- 交互：`switchSection`、`openDrawer` / `closeDrawer`、`selectMode`、`selectHataScene`、`toggleODULO` / `toggleLNBLO`、`selectDopplerDir`、`readGPS`
- 设置：`switchLang`、`switchTheme`、`showSettingsPopup` / `hideSettingsPopup`、`showAbout` / `hideAbout`

### 本地存储键

| Key | 内容 |
|-----|------|
| `aimsat_inputs` | 各模块输入框的数值（防抖保存） |
| `aimsat_section` | 上次停留的模块编号 |
| `aimsat_settings` | 语言（`zh` / `en`）与主题（`dark` / `light`） |

---

## 计算模型与常量

| 常量 | 取值 | 用途 |
|------|------|------|
| 地球平均半径 | 6371.009 km | 球面近似：视距、菲涅尔、对地测量 |
| WGS-84 长半轴 | 6378137.0 m | 椭球坐标 / 卫星几何计算 |
| WGS-84 扁率倒数 | 298.257223563 | 椭球参数 |
| CGCS2000 / 北京54 扁率倒数 | 298.257222101 | 可选椭球（`selectEllipsoid`） |
| 地球引力常数 GM | 3.986004418×10¹⁴ m³/s² | 轨道速度与周期 |
| 玻尔兹曼常数 k | 1.38064852×10⁻²³ J/K | 噪声功率 / G/T |
| 光速 c | 299792458 m/s | 时延、波长、自由空间损耗 |
| 地球自转周期 | 86164 s | 多普勒与 GEO 条件 |

主要公式（与页面说明一致）：

- 第一菲涅尔区半径：`r = √(3×10⁵ / f × d1·d2 / (d1 + d2))`（f: MHz，d: km，r: m）
- 自由空间损耗：`FSPL(dB) = 20log₁₀(d) + 20log₁₀(f) + 32.45`（d: km，f: MHz）
- 链路预算：`P_rx = EIRP − L_path + G_rx − L_rx`；`噪声功率 = k·T·B`；`G/T = G_rx − 10log₁₀(T)`
- 抛物面天线增益：`G = 10log₁₀(η·(πDf/c)²)`，`3dB 波束宽度 ≈ 70λ/D`，`第一零点 ≈ 2×3dB 波束宽度`
- Okumura-Hata：`69.55 + 26.16log₁₀f − 13.82log₁₀h_te − a(h_re,f) + (44.9 − 6.55log₁₀h_te)log₁₀d`，按场景选取修正项 `a(h_re,f)`
- BLH ↔ XYZ：标准 WGS-84 大地坐标与空间直角坐标互转（迭代求解纬度）
- 多普勒：`f_d = f · v_r / c`，近圆轨道速度 `v = √(GM/r)`，周期 `T = 2πr/v`

> 说明：`js/aimsat.js` 的计算逻辑由原始 C++/Qt 版本（`aimSat.cpp` / `aimSat.h`）1:1 移植，`test/index.html` 中的用例用于回归验证移植一致性。

---

## 使用技巧

1. **对星测量**默认预置 GEO 卫星高度 `35786 km`，输入卫星定点经度、纬度（GEO 为 0）即可得到地面站所需仰角、方位角、极化角与往返时延；点击「获取位置」可用 GPS 填入站点经纬度。
2. **链路预算**中发射功率支持 dBW 与 W 双向换算；切换「Okumura-Hata」后会自动展开天线高度与场景选择（大城市 / 中小城市 / 郊区 / 农村）。
3. **上下频率变换**需先确认「高本振 / 低本振」状态：BUC 与 LNB 旁的文字按钮可点击切换；先填发射频率再点「发送→接收」，或先填接收频率再点「接收→发送」。
4. **信噪比换算**以调制阶数 M（BPSK=1）与内码码率（如 `1/2`）为基准，在 (C+N)/N、SNR、Es/No、Eb/No 之间任意一项输入即可联动推算出其余各项与 EVM。
5. **天线架高**中折射因子为 1 表示大气无折射，数值越大表示折射越强；高度与频率均需为正数才会输出有效结果。
6. 所有输入框实时校验，越界或非正数会显示红色边框且不更新结果。

---

## 兼容性

- 现代 Chrome / Edge / Safari / Firefox 及 Android WebView（Android 8.0+）。
- 定位依赖 `navigator.geolocation` 或 Cordova `cordova-plugin-geolocation`。
- 震动反馈依赖 `navigator.vibrate` 或 `cordova-plugin-vibration`，不支持的设备静默降级。

---

## 免责声明

本项目提供的所有计算结果仅供工程估算与现场参考，不构成设计依据。实际卫星链路设计与施工请以设备厂商参数、正式链路预算软件及现场实测为准。因使用本工具产生的任何直接或间接损失，作者不承担责任。

---

© aimSAT · LiML

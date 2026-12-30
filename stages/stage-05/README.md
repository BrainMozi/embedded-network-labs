# 阶段五：双车协同换道联合仿真

B 在前方原车道尝试并入 A 所在的车道。PreScan 执行并回读车辆状态；Simulink 按 0.05 s 更新 A 的让行策略和 B 的纵、横向策略，以双向理想 V2V 报文交换车辆状态。道路的 20–200 m 是换道窗口，250 m 是计时线。

## 实验结果

在同一初始工况下，将 A 的避让系数 β 和 B 的换道阈值 θ 分别从 0 到 1 按 0.05 扫描。441 组网格中，250 组合规完赛、64 组碰撞、127 组未碰撞但未合规完成换道。综合最优为 **β=0.60、θ=0.70**：峰值危险指数 **0.09871**，两车过线用时之和 **22.618 s**，B 在 **190.93 m** 完成换道。邻点（0.60，0.65）提早到 172.74 m 完成，峰值风险相同，总用时多约 0.198 s。

- [风险–总用时散点图](sweep_results/scatter.png) · [策略热力图](sweep_results/heatmap.png) · [结果汇总 CSV](sweep_results/summary.csv)
- [六组工况同步录屏（MP4）](media/six-cases.mp4) · [数学模型与逐拍更新](数学模型与逐拍更新.md)

热力图对碰撞格使用显示上限；原始综合分仍留空。两车没有都到达 250 m 的组不补造总用时。批跑保留 PreScan 写入和回读，只关闭渲染；视频来自实时 VisViewer 展示，而不是根据日志生成的回放。

## 工程与数据

| 位置 | 内容 |
|---|---|
| `experiments/Task1_Live3D/Task1_CoopLaneChange/` | 实时 3D 自制场景、配对 Compilation Sheet 和在线运动逻辑。 |
| `experiments/Task1_ClosedLoop/Task1_CoopLaneChange/` | 数值联仿自制场景与配对模型。 |
| `task1_logic/`；`tools/` | 策略、报文、积分与碰撞；建模、预设、批跑和统计脚本。 |
| `Task1_CoopLaneChange.xodr` | 自制 OpenDRIVE 双车道。 |
| `sweep_results/cases/` | 每个 MAT 含 A、B 两车 N×38 的逐拍记录、参数和单次实际运行耗时。`b12_t14` 对应 0.60 / 0.70；`ref` 对应 0.65 / 0.46。 |

## 在本机复现

验证环境为 Windows、PreScan 8.5.0、MATLAB/Simulink R2025a、MinGW 8.1，使用 Normal 模式。遵循阶段三的公开目录约定：不分发 PreScan/MATLAB 安装包、授权文件、原厂插件/资源或生成缓存。将实验放在纯 ASCII 路径，使用自己已安装的 PreScan 恢复原厂依赖并生成 `.pb`、`.pepb`、可视世界等构建产物。两份模型同名，请不要同时打开。若需重新生成 Compilation Sheet，先保留仓库中的已接线 `.slx`；对新生成的未接线模型运行 `tools/task1_build_model.m`，Live3D 再运行 `tools/task1_enable_live3d_button.m`，而不是直接覆盖已接线路径后就开跑。

实时展示：用 PreScan 打开 Live3D 对应 `.pex`，**File → Show 3D World**。配置 `Start-Task1-Live3D.local-example.cmd` 的软件路径后启动 MATLAB，输入 `task1_demo_case` 选择参数，再点 Simulink **Run**。只改参数时无需重复生成场景。

有完整 442 组逐拍数据时，安装 Python、NumPy、SciPy、Matplotlib，在此目录执行 `python tools/task1_sweep_analysis.py sweep_results` 可重新统计和绘图。若仓库只保留代表组，直接查看汇总表、图片和视频；分析脚本不会拿精选数据冒充完整网格。要重跑数值实验，可在已初始化的 MATLAB 中调用 `task1_sweep(数值实验绝对路径, 新结果目录)`。

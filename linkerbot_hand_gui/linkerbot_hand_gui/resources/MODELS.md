# 可选模型安装

页面点击“获取模型”，确认当前设备型号和资源大小，再点“下载安装模型”。资源下载到运行上位机的电脑，无需安装 Git 或 Git LFS。下载期间查询、控制继续工作；页面显示进度，失败时显示原因并可重试。

安装器从 doc.linkerhub.work 下载固定版本的官方模型，依照包内 model-index.json 逐文件校验尺寸和 SHA256。每次下载所选型号的完整左右手、URDF、网格及 decoder，现有其他型号保留。校验完成后原子替换 manifest，自动刷新，无需重连设备。支持 L6、O6、L20Lite、L30；其他型号暂无可下载模型时明确显示，不猜测兼容型号。基础安装包仅携带小型资源索引，不包含模型网格。

默认目录：Linux ~/.local/share/linkerbot-hand-web/models（遵循 XDG_DATA_HOME）；Windows %LOCALAPPDATA%/linkerbot-hand-web/models。可用 --model-dir 指定目录。网页显示实际目录。

当前固定版本：d0224b8da58802fe7cb2e35dcc9771693c4543b6。
源仓库：https://github.com/linker-bot/linker-sim-assets
目录：src/linker_robot_assets/assets/components/hands

离线安装可从已安装模型的主机复制完整模型目录，再点击“刷新模型”。现有目录校验失败时在线安装不会覆盖，应修复资源或使用空目录。不要在运行中手动覆盖已加载文件。

“显示模型区域”保留按型号的偏好。没有模型时不保留三维占位；关节控制右侧显示全部关节角度曲线。关闭显示时释放 WebGL 资源，滑块保持紧凑宽度。

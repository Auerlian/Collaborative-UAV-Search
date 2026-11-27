# MA52 环境与 Computer Vision 交接文件

本目录保存 Ma 于 2026-11-27 提供的四个原始文件，未修改压缩包和上传指南内容。
本次交接所在分支为 **MA_CV**，由原来的 `ma-furniture-labels` 分支改名而来，保留原有家具照片、标注及提交历史。

| 文件 | 用途 |
| --- | --- |
| MA52_CV_Handoff.zip | 环境与视觉模块整合交接包，包含集成说明及验证脚本。建议队友优先使用这一包。 |
| MA52_Environment.zip | 可单独使用的 MA52 环境、52 个小人、模型纹理、坐标与启动工具。 |
| Computer_Vision.zip | 可单独使用的视觉模型权重、检测代码、ROS 相机接入及测试样本。 |
| GITHUB_UPLOAD_GUIDE_ZH.md | 原始导出时提供的上传指南，作为原始资料保留。 |

三个 ZIP 通过 Git LFS 保存。两个环境 ZIP 超过 GitHub 普通 Git 的 100 MiB 单文件上限；需要 Git LFS 才能取得完整文件。
整合 ZIP 已包含环境及视觉模块，单独的两个 ZIP 供分开取用，不必全部解压后重复叠放。

## 获取文件（Ubuntu / Git Bash）

安装 Git 和 Git LFS 后，在新目录运行：

```bash
git lfs install
git clone --single-branch --branch MA_CV https://github.com/Auerlian/Collaborative-UAV-Search.git
cd Collaborative-UAV-Search
git lfs pull
cd handoff/MA52_CV_Handoff
sha256sum -c SHA256SUMS.txt
unzip MA52_CV_Handoff.zip
```

私有仓库需要团队账号的访问权限。解压后查看 `MA52_CV_Handoff` 中的 README 与集成指南，按其说明验证资源、安装视觉依赖并启动。
GitHub 网页上下载的文件也应通过 SHA-256 校验。若 ZIP 只有几百字节且内容以 `version https://git-lfs.github.com/spec/v1` 开头，拿到的是 LFS 指针，请使用 `git lfs pull`。

原始 `GITHUB_UPLOAD_GUIDE_ZH.md` 中提到的 `feature/ma52-cv-handoff` 是导出时的建议分支，本次实际分支为 `MA_CV`。
许可、来源、模型配置和运行条件以各包内文档为准，保留上游来源与许可文件，供已授权的团队内部交接。

`SHA256SUMS.txt` 对四个原始交付文件提供 SHA-256；它们与本地提供的文件字节完全一致。

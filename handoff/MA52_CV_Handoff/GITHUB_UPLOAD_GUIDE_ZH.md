# MA52 和 CV 交接上传指南

这次导出供团队检查。本次交付没有创建远端分支、推送或开 PR。授权的 GitHub 连接已能读取该私有仓库。计划使用独立分支 `feature/ma52-cv-handoff` 和子目录 `handoff/MA52_CV_Handoff/`。

## 检查账号、权限和分支

```bash
git --version
gh auth status -h github.com
# 尚未登录时通过浏览器授权
gh auth login --hostname github.com --git-protocol https --web
gh auth setup-git
repo=Auerlian/Collaborative-UAV-Search
branch=feature/ma52-cv-handoff
gh api "repos/$repo" --jq '{name:.full_name,private:.private,base:.default_branch,can_push:.permissions.push}'
git ls-remote --heads "https://github.com/$repo.git"
clone_dir=$(mktemp -d)
git clone https://github.com/Auerlian/Collaborative-UAV-Search.git "$clone_dir/team"
cd "$clone_dir/team"
git fetch --prune origin
git branch -avv
git status --short --branch
git ls-remote --heads origin "refs/heads/$branch"
```

确认账号有 Write 权限、主分支确为 main 且目标分支还未存在，再运行：

```bash
git switch -c "$branch" origin/main
```

若同名远程分支已存在，先看它是谁的、基于哪个提交。只有确认属于自己的任务才切到该远程分支继续追加提交。遇到组员的同名分支时为这次交接另取分支名。

## 审查再暂存

确认依赖的资产可按许可证用于该私有仓库，并保持访问范围限于获准的队员。若权属未确认，可先用团队已经授权的存储交付对应完整 ZIP，并在分支中提交代码、许可文档和校验清单。使用资产 SHA-256 让领取者核验是否为同一版。对权属未确认的文件保持受控共享，上传指南的命令仅在取得许可后使用。

```bash
release="/home/fjh/桌面/hw1_IR/assignment/handoff/MA52_CV_Handoff"
bundle="handoff/MA52_CV_Handoff"
test ! -e "$bundle" && mkdir -p "$bundle" && cp -a "$release/." "$bundle/"
bash "$bundle/scripts/verify_assets.sh"
git status --short --untracked-files=all
git check-ignore -v -- "$bundle/MA52_Environment/scene/world.template.sdf" \
  "$bundle/MA52_Environment/assets/fuel_05/materials/textures/Bed_Normal.png" \
  "$bundle/Computer_Vision/weights/best_optimized.pt"
git ls-files --others --ignored --exclude-standard -- "$bundle"
find "$bundle" -type f -size +50M -print
```

`git check-ignore` 无输出且返回 1 表示给定文件不被忽略。若被忽略，逐条修正子目录规则并复查。确保暂存目录只有导出的项目内容。完整的场景模型、纹理、权重和清单都需要随所选分发渠道一起交付。

## 文件大小和 LFS

实际最大单文件约 17.73 MiB，权重约 5.22 MiB。按 GitHub 当前常规 Git 上限，单独的运行文件可以用普通 Git。环境和整合 ZIP 各超过 100 MiB 的情况下，使用授权的附件存储、私有 GitHub Release 或 LFS，避免同时提交整包 ZIP 和解压副本。交付目录自带 .gitattributes，上传时保留它，使 Git 在不同操作系统上保留资源的原始换行和 SHA-256。GitHub 对普通 Git 的单文件警告线为 50 MiB，阻止大于 100 MiB 的单文件。核对团队 LFS 权限、流量和存储额度。[GitHub 大文件限制](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github)

若团队决定使用 LFS，可在第一次暂存时只跟踪该子目录里的权重（需要已安装 `git-lfs`）。

```bash
git lfs install
git lfs track "handoff/MA52_CV_Handoff/Computer_Vision/weights/*.pt"
git add -- .gitattributes
git add -- "$bundle"
git lfs ls-files
git lfs fsck
```

如团队选择普通 Git，只运行 `git add -- "$bundle"`。对个别未来新增的超过上限的 mesh 或大纹理，优先为精确路径设置 LFS 规则，并同时提交 `.gitattributes`。Release 方式应在批准后提供实际发布链接，组员使用 `gh release download <tag> -R Auerlian/Collaborative-UAV-Search -p 'MA52_CV_Handoff.zip'`。同时交付对应 `.zip.sha256` 并在解压前执行 `sha256sum -c MA52_CV_Handoff.zip.sha256`。当前版本没有远端发布链接。[GitHub Releases](https://docs.github.com/en/repositories/releasing-projects-on-github/about-releases)

## 提交、推送、开 PR

```bash
git status
git ls-files --stage -- "$bundle"
git diff --cached --stat
git diff --cached --name-only
git diff --cached --check
git commit -m "Add complete MA52 environment and CV integration package"
git push -u origin feature/ma52-cv-handoff
gh pr create --draft --base main --head feature/ma52-cv-handoff \
  --title "MA52 environment and computer vision integration handoff" \
  --body "Adds the audited MA52 runtime scene, pinned detector, and standalone multi-camera integration."
```

把实际推送后可访问的分支链接和 PR 地址发给组员。分支地址按 https://github.com/Auerlian/Collaborative-UAV-Search/tree/feature/ma52-cv-handoff 构成。提交前核对没有误含凭据、缓存、虚拟环境或训练集。若远端已有新提交，先 `git fetch` 查看差异，避免 force push。由团队维护者决定是否合并。

## 组员在干净目录复验

```bash
check_dir=$(mktemp -d)
git clone --branch feature/ma52-cv-handoff \
  https://github.com/Auerlian/Collaborative-UAV-Search.git "$check_dir/team"
cd "$check_dir/team"
# 仅在发布采用 LFS 时运行
git lfs pull
git lfs fsck
git submodule status
cd handoff/MA52_CV_Handoff
bash scripts/verify_assets.sh
head -c 128 Computer_Vision/weights/best_optimized.pt | grep -a 'git-lfs.github.com/spec' || true
bash scripts/launch_ma52.sh --drones 1
```

交接模块自身没有 Git submodule。如果团队主仓库的其他部分需要其 submodule，查看根目录 `.gitmodules`，再运行 `git submodule update --init --recursive` 获取对应版本。核对视觉 README，安装依赖后在另一个终端运行：

```bash
cd Computer_Vision
CV_PYTHON=.venv/bin/python bash test_cv.sh --preview-dir /tmp/ma52-check
source /opt/ros/jazzy/setup.bash
.venv/bin/python ros_camera.py --camera drone_0 /drone_0/image /drone_0/detections
```

有完整的场景校验、可见 Gazebo 场景、模型哈希匹配、正负样本输出及真实相机的检测输出后，再确认交接完成。LFS 指针会在最后一轮验证中被 SHA-256 检出。

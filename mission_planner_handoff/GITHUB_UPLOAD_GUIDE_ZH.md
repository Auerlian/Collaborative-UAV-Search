# Mission Planner 独立分支上传指南

目标仓库为 `Auerlian/Collaborative-UAV-Search`，建议新分支 `feature/mission-planner-final`，仓库内使用独立目录 `mission_planner_final/`。本次已用连接器读取私有仓库并核对写权限信息，稍后应以你自己终端的认证结果为准。

## 检查权限并创建分支

安装 Git 和 GitHub CLI 后执行以下命令。首次登录时在浏览器完成认证。

```bash
git --version
gh auth status -h github.com
# 仅在尚未登录时执行
gh auth login --hostname github.com --git-protocol https --web
gh auth setup-git
repo=Auerlian/Collaborative-UAV-Search
branch=feature/mission-planner-final
gh api "repos/$repo" --jq '{name:.full_name,base:.default_branch,can_push:.permissions.push}'
workspace=$(mktemp -d)
git clone "https://github.com/$repo.git" "$workspace/project"
cd "$workspace/project"
git fetch --prune origin
git branch -avv
git status --short --branch
git ls-remote --heads origin "refs/heads/$branch"
```

确认返回 `can_push: true`、默认分支为 main、最后一条查询没有同名分支，再从最新的团队基线创建独立分支。如果同名分支已出现，先与所有者确认。组员的已有分支或 main 继续由团队维护。

```bash
git switch -c "$branch" origin/main
```

## 解压源码并检查暂存内容

```bash
handoff_dir='/home/fjh/桌面/hw1_IR/assignment/handoff'
(cd "$handoff_dir" && sha256sum -c Mission_Planner_GitHub_Ready.zip.sha256)
unpack=$(mktemp -d)
unzip "$handoff_dir/Mission_Planner_GitHub_Ready.zip" -d "$unpack"
(cd "$unpack/Mission_Planner_Handoff" && sha256sum -c SHA256SUMS.txt)
test ! -e mission_planner_final && cp -a "$unpack/Mission_Planner_Handoff" mission_planner_final
git status --short --untracked-files=all
git check-ignore -v -- mission_planner_final/start_search.sh mission_planner_final/mission_planner/config.yaml
git ls-files --others --ignored --exclude-standard -- mission_planner_final
git add -- mission_planner_final
git status --short
git diff --cached --stat
git ls-files --stage -- mission_planner_final
git diff --cached -- mission_planner_final/start_search.sh
```

`git check-ignore` 没有输出且返回 1 表示该路径可正常暂存。若上一条忽略清单列出了必要的证据或配置，先定位对应的规则。查看逐文件交付清单，保留子目录的 `.gitattributes`，这样 Git 不会改变已校验文件的换行字节。GitHub Ready ZIP用于传输，提交时暂存解压的源文件。答辩视频、原始录屏、训练图片、虚拟环境和凭据从源码提交中排除。

## 模型、场景和视频附件

源码 ZIP 的运行依赖由完整演示 ZIP 或团队获准的原始 MA52 场景和正式权重提供。完整演示 ZIP 超过普通 Git 的单文件 100 MiB 限制。建议把演示 ZIP、最终 MP4 和相应 SHA-256 放到获准的私有 Release 或团队文件区，向组员提供实际下载链接。源代码的历史数据、凭据及录屏在附件流程中也无需上传。场景和权重的共享范围由各自许可决定。若维护者要求用 LFS，核对额度后只跟踪明确的附件路径。[GitHub 文件大小限制](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github) · [GitHub Releases](https://docs.github.com/en/repositories/releasing-projects-on-github/about-releases)

```bash
# 仅当团队明确选择 LFS 附件目录时
git lfs install
git lfs track "release_assets/MA52_CV_MissionPlanner_Full_Demo.zip"
git add .gitattributes
git add release_assets/MA52_CV_MissionPlanner_Full_Demo.zip
git lfs ls-files
git lfs fsck
```

## 提交、推送及 Pull Request

```bash
git diff --cached --stat
git commit -m "Add validated MA52 Mission Planner handoff"
git push -u origin feature/mission-planner-final
gh pr create --draft --base main --head feature/mission-planner-final \
  --title "Mission Planner final handoff" \
  --body "Adds the validated single-room Mission Planner, interface documentation and deployment evidence. Mapping and pose remain simulation inputs."
gh pr view --json url,headRefName,baseRefName,isDraft
```

把实际生成的 PR 链接和分支地址发给组员。预期分支 URL 为 `https://github.com/Auerlian/Collaborative-UAV-Search/tree/feature/mission-planner-final`，推送后再核实。后续更新先 fetch 和检查差异，再向自己的分支追加提交。合并由仓库维护者决定。

## 在另一份干净 clone 复验

```bash
check_dir=$(mktemp -d)
git clone --branch feature/mission-planner-final https://github.com/Auerlian/Collaborative-UAV-Search.git "$check_dir/verify"
cd "$check_dir/verify/mission_planner_final"
sha256sum -c SHA256SUMS.txt
# 从组员获准的交付件提供精确资源
python3 handoff/tools/provision.py --scene /path/to/Ma_EnvGen_52People_20261115 --weights /path/to/best_optimized.pt
bash handoff/tools/setup.sh
bash start_search.sh
```

使用 LFS 发布附件时，在验证 clone 中先执行 `git lfs pull` 和 `git lfs fsck`。校验附件的 SHA-256 后解压，按其 README 验证实际启动。若 GitHub Release 提供 ZIP，则用 `gh release download <tag> -R Auerlian/Collaborative-UAV-Search -p 'MA52_CV_MissionPlanner_Full_Demo.zip'` 获取，配合同批次 .zip.sha256 文件。只看到 Git LFS 指针或推送成功时，校验与启动仍需完成。

# Mission Planner 团队代码上传指南

目标仓库为 `Auerlian/Collaborative-UAV-Search`。首次交接把经过验证的内容放在仓库内独立子目录 `mission_planner_handoff/`。这样，组员现有 ROS 工作区和同名 README 可以继续使用。下面的命令用于 Bash。先保管好 ZIP、补丁与验收记录，本机的 assignment 工作目录没有 Git 历史。

## 1. 登录并检查仓库权限

安装 Git 和 GitHub CLI 后在自己的终端操作。使用浏览器完成授权，令牌只交给凭据管理器。若团队使用组织 SSO，还需要管理员批准相应的授权。

```bash
git --version
gh --version
gh auth status -h github.com
# 仅在尚未登录时执行
gh auth login --hostname github.com --git-protocol https --web
gh auth setup-git
repo=Auerlian/Collaborative-UAV-Search
branch=feature/fan-mission-planner-handoff
gh api "repos/$repo" --jq '{name:.full_name, default_branch:.default_branch, push:.permissions.push}'
git ls-remote --heads "https://github.com/$repo.git"
```

仓库名、默认分支和 `push: true` 应符合团队约定。404 同时可能表示地址错误或账号无权看到私有仓库。此时请管理员确认地址，向账号授予该仓库 Write 并接受邀请。如果通过 GitHub App 操作，还要为 App 启用该仓库的 Contents 及 Pull requests 写权限。

## 2. 从真实远端历史创建分支

使用新的工作目录。此处假定以上查询确认默认分支为 main。

```bash
work=$(mktemp -d)
git clone "https://github.com/$repo.git" "$work/team"
cd "$work/team"
git remote -v
git fetch --prune origin
git branch -avv
git status --short --branch
git ls-remote --heads origin "refs/heads/$branch"
```

如果最后一条命令没有输出，从团队 main 创建自己的分支。

```bash
git switch --create "$branch" origin/main
```

如果已有同名远端分支，先查看归属和差异。只有确定它是自己的交接分支才使用 `git switch --track "origin/$branch"`。若同名分支属于他人，选用新的分支名并在后续 push 和 PR 中使用该名称。EnvironmentGeneration、Slam-optimization 等分支可用 `git log --oneline --decorate --all -20` 查阅。

## 3. 首次导入补丁，检查文件，再提交

本地补丁从发布载荷生成，其中所有目标文件都位于 `mission_planner_handoff/`。补丁没有模拟任何远端提交历史。示例路径指向本次工作站，其他电脑请换成自己的补丁路径。首次导入前，该子目录应不存在。

```bash
patch_file='/home/fjh/桌面/hw1_IR/assignment/handoff/Mission_Planner_Team_Handoff.patch'
git apply --stat "$patch_file"
git apply --check --index "$patch_file" && git apply --index "$patch_file"
git diff --cached --stat
git diff --cached --check
git status --short --branch
git diff --cached --name-only | less
git diff --cached -- mission_planner_handoff/start_search.sh
git commit -m "Add validated MA52 single-room Mission Planner handoff"
git push --set-upstream origin "$branch"
```

如 `--check` 失败，先检查现有内容和路径冲突，再逐项处理。日常修改时，在 `mission_planner_handoff/` 内编辑代码，使用 `git diff` 查看尚未暂存的改动，用 `git add -- 具体文件路径` 或 `git add -p` 选择本次变更。提交前检查差异和相应测试。已暂存且不想提交的文件可用 `git restore --staged -- 路径` 移出暂存区。

## 4. 创建草稿 PR，在线核查

```bash
cat > "$work/pr-body.md" <<'PR'
Adds the MA52 single-room search planner, operator controls, validation evidence and team interface contracts. See handoff/VALIDATION_SUMMARY.md inside the package for the tested configuration, current results and failures.

The simulation uses SDF geometry and diagnostic Gazebo pose. A completed room indicates geometric coverage. SLAM integration, multi-UAV task ownership, online local navigation and unique-human confirmation remain team integration tasks.
PR
gh pr create --repo "$repo" --base main --head "$branch" --draft \
  --title "Mission Planner: Single-Room Autonomous Search and Team Handoff" \
  --body-file "$work/pr-body.md"
gh pr view "$branch" --repo "$repo" --json url,isDraft,baseRefName,headRefName
gh pr view "$branch" --repo "$repo" --web
gh api "repos/$repo/contents/mission_planner_handoff?ref=$branch" --jq '.[].name'
```

在页面检查 base、head、Files changed、自动检查和 ZIP 中的清单。把实际返回的 PR 链接交给组员审阅。[GitHub CLI 的 PR 创建说明](https://cli.github.com/manual/gh_pr_create)

## 5. 更新同一 PR 和处理冲突

编辑和测试后，使用 `git add`、`git commit` 和 `git push`。推送到同一 head 分支会自动更新现有 PR。多人同时修改时先 `git fetch origin`，检查 `git status --short --branch`。已经推送且多人协作的功能分支，可在该功能分支合入 main 的更新。

```bash
git switch "$branch"
git fetch origin
git merge origin/main
# 如果有冲突，打开 git status 标记的文件，与对应模块负责人确认，再按文件暂存。
git status
# 若产生冲突且决定放弃这次未完成的 merge，用 git merge --abort。
# 解决冲突并逐项 git add 后才需完成合并提交。
# 测试通过后再 git push。
```

| 命令 | 在此流程中的作用 |
|---|---|
| git fetch | 下载远端引用，供查看新提交与差异。 |
| git switch | 切换当前工作分支，配合 --create 从指定基点创建分支。 |
| git add | 将选择的改动放入下次提交的暂存区。 |
| git commit | 将当前暂存区记录为本地提交。 |
| git push | 将本地提交发送到指定远端分支。 |
| git pull | 获取并整合当前跟踪分支的更新。干净工作区可用 git pull --ff-only，仅允许快进。 |
| git merge | 在当前分支合入另一分支，保留已有提交身份。 |
| git rebase | 将本地提交重放到新的基点，提交 ID 会变化。仅在明确属于自己的未发布分支使用。 |

## 6. 大文件、保密与提交边界

本交接采用带 SHA-256 的独立资源安装流程。MA52 资源包和检测权重的取得方式见发布载荷 README。核对来源与许可后再使用 LFS 或受控发布附件，Git LFS 本身不提供再分发许可。普通 GitHub Git 仓库对单个文件有大小上限；上传前结合实际仓库规则核查。[GitHub 大文件说明](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github)

```bash
git diff --cached --name-only
git diff --cached --numstat
git ls-files -s -- mission_planner_handoff
```

重点检查训练照片、raw_photo、模型权重、虚拟环境、ROS 日志、.env、SSH 私钥和令牌。上传采用经验证的交接载荷与逐文件暂存，发布时保留原作者、资源出处和实验限制。共享分支发生 non-fast-forward 拒绝时先检查分叉，避免 force push。PR 最终是否合并由仓库维护者决定。

# Uploading this handoff from Windows

This ZIP is a transfer archive. Extract it first and upload the contents of `uav_search_yolo/` as repository files; do not upload the ZIP as if it were a source tree. Before making a repository public, obtain the project owners' approval for the code/model and review `reports/asset_licenses.md`. The separately obtained scene, raw photos, logs and environments must stay outside Git unless the rights holders approve publication.

## GitHub Desktop

1. Install GitHub Desktop. Git LFS is optional for the current package. Extract the archive to a short ASCII path, e.g. `C:\work\uav_search_yolo`.
2. Select **File → Add local repository**. If none exists there, choose **Create a repository**, select the extracted folder and create it locally.
3. Optional for future larger checkpoints: install Git LFS, then run `git lfs install` and `git lfs track "models/*.pt"` before staging the weights.
4. Check that the Changes list excludes `.venv-yolo`, `raw_photo`, `current_others/logs` and `Ma_EnvGen_52People_20261115`. Commit, then use **Publish repository** and choose visibility.

## Git commands

```powershell
cd C:\work\uav_search_yolo
git init
git add .
git status
git commit -m "Add UAV search handoff"
# Create a repository on GitHub yourself, then:
git remote add origin <YOUR_REPOSITORY_URL>
git branch -M main
git push -u origin main
```

Do not type the angle-bracket placeholder literally. The weights are about 5.5 MB and are under both GitHub's regular Git 100 MiB hard per-file limit and its 25 MiB browser per-file limit; LFS is optional for future model versions and is not required for the current model size. The browser limits each upload to 100 files and is unsuitable for uploading a large extracted tree in one operation. Git warns on files above 50 MiB, rejects regular Git files above 100 MiB, and has separate LFS limits/quotas. See https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github and https://docs.github.com/en/repositories/working-with-files/adding-a-file-to-a-repository.

This project is intended to run on Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic. Windows here is only for transfer and upload.

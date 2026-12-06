# 第12组协作说明

## 提交改动

1. 接受仓库邀请后，用自己的 GitHub 账号克隆仓库。首次提交前，在本地设置自己的 Git 作者姓名和 GitHub 已验证邮箱，也可以使用 GitHub 提供的隐私邮箱。
2. 从最新的 `main` 建立任务分支，例如 `encoder-calibration`。按实际改动提交，说明写成“修正右轮反转计数方向”这类具体动作。
3. 推送分支并发起以 `main` 为目标的 Pull Request。填写改动、验证结果和关联任务，请组长核对。
4. 联调通过后由组长合并。固件和上位机接口一起改动时，验证连接、低速运行和停车。

```bash
git clone https://github.com/CITYSTARFINE/ros2-racing-car-team12.git
cd ros2-racing-car-team12
git switch main
git pull --ff-only
git switch -c encoder-calibration
```

源码、运行说明、配置示例和小型测试记录随任务提交。视频及原始材料放组内共享目录，在测试记录中填写试验编号。Wi-Fi 凭据和密钥保存在本地。

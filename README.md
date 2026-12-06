# 第12组 ROS 2 竞速小车

软件工程实践课程项目。仓库从当前源码快照开始记录后续修改。

- `firmware/component/` 保存电机驱动、编码器、轮速控制和差速运动学源码。
- `firmware/main/main.c` 保存车载固定路线入口。
- `examples/oval/oval_demo_main.c` 保存椭圆路线示例入口。

当前目录是 ESP-IDF 源码快照。构建和烧录需要补齐与运行版本匹配的工程配置。两个入口分别定义 `app_main`，每次构建选择其中一个。后续联调时补入实际使用的 ROS 2 功能包、micro-ROS 工程配置和启动命令。

## 小组协作

- [分支和提交说明](CONTRIBUTING.md)
- [成员贡献登记](docs/contributions.md)
- [答辩联调清单](docs/demo-checklist.md)

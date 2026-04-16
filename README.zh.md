# unitree-mujoco-mcp

[English](./README.md) | **中文**

ROSClaw MCP Server for **Unitree 机器人** via MuJoCo 仿真。

支持: G1, Go2, Go2w, H1, H2, B2, B2w, A2, R1

Part of the [ROSClaw](https://github.com/ros-claw) Embodied Intelligence Operating System.

## 概述

该 MCP server 使 LLM agents (Claude, GPT-4 等) 能够通过 Model Context Protocol 在 MuJoCo 物理仿真中模拟和控制 Unitree 机器人。它提供了一个安全的虚拟环境用于机器人开发和测试。

```
LLM Agent ──MCP──► unitree-mujoco-mcp ──MuJoCo──► 仿真机器人
```

## 功能特性

- **多机器人支持**: 模拟任意 Unitree 机器人 (G1, Go2, H1, B2, A2, R1)
- **真实物理**: 高精度 MuJoCo 仿真，具有准确的动力学
- **可视化渲染**: 机器人状态的交互式 3D 可视化
- **控制接口**: 位置控制、力矩控制和关节级命令
- **状态监控**: 实时关节位置、速度和身体姿态
- **Sim-to-Real**: 与 unitree_sdk2 API 兼容，便于迁移

## 支持的机器人

| 型号 | 类型 | 自由度 | 功能特性 | MJCF 场景 |
|-------|------|-----|----------|------------|
| **G1** | 人形 | 23 | 行走, 手臂控制 | `g1/scene.xml` |
| **Go2** | 四足 | 12 | 小跑, 疾驰 | `go2/scene.xml` |
| **Go2w** | 四足+轮 | 12 | 混合运动 | `go2w/scene.xml` |
| **H1** | 人形 | 20 | 行走, 手臂控制 | `h1/scene.xml` |
| **H2** | 人形 | 20 | 行走, 手臂控制 | `h1/scene.xml` |
| **B2** | 四足 | 12 | 工业级, 重载 | `b2/scene.xml` |
| **B2w** | 四足+轮 | 12 | 工业+轮式 | `b2w/scene.xml` |
| **A2** | 四足 | 12 | 敏捷, 教育 | `go2/scene.xml` |
| **R1** | 轮式 | 4 | 导航, 配送 | `r1/scene.xml` |

## 安装

### 前提条件

1. **MuJoCo** (通过 pip 自动安装)
2. **Unitree MuJoCo 模型**: 克隆 unitree_mujoco 仓库

```bash
# 克隆 unitree_mujoco 获取机器人模型
git clone https://github.com/unitreerobotics/unitree_mujoco.git

# 克隆此 MCP server
git clone https://github.com/ros-claw/unitree-mujoco-mcp.git
cd unitree-mujoco-mcp

# 使用 uv 安装 (推荐)
uv venv --python python3.10
source .venv/bin/activate
uv pip install -e .

# 或使用 pip
pip install -e .
```

### 依赖

```bash
# 核心依赖 (自动安装)
pip install mujoco>=3.0.0 numpy>=1.24.0 mcp[fastmcp]

# 可选: 用于 sim-to-real 测试
pip install unitree_sdk2_python
```

## 快速开始

### 作为 MCP Server 运行

```bash
# stdio transport (for Claude Desktop / MCP clients)
python src/unitree_mujoco_mcp_server.py

# 或使用安装的入口点
unitree-mujoco-mcp
```

### 启动仿真

```python
# 列出可用机器人
list_robots()

# 获取机器人信息
get_robot_info(robot_id="g1")

# 启动可视化仿真
start_simulation(robot_id="g1", render=True)

# 或启动 Go2 仿真
start_simulation(robot_id="go2", render=True)
```

### 控制机器人

```python
# 设置特定关节位置
set_joint_positions(
    robot_id="g1",
    positions={
        "left_shoulder_pitch": -1.57,
        "left_elbow": -1.0
    },
    duration=2.0
)

# 应用原始控制值
apply_control(robot_id="g1", controls=[0.0] * 23)

# 暂停/恢复仿真
pause_simulation(robot_id="g1")
resume_simulation(robot_id="g1")

# 重置仿真
reset_simulation(robot_id="g1")
```

### Claude Desktop 配置

添加到你的 `claude_desktop_config.json`:

```json
{
  "mcpServers": {
    "unitree-mujoco": {
      "command": "python",
      "args": ["/path/to/unitree-mujoco-mcp/src/unitree_mujoco_mcp_server.py"],
      "transportType": "stdio",
      "description": "Unitree MuJoCo Simulation"
    }
  }
}
```

## 可用工具

### 仿真管理

| 工具 | 描述 |
|------|-------------|
| `list_robots` | 列出所有支持的机器人 |
| `get_robot_info` | 获取机器人配置 |
| `start_simulation` | 启动 MuJoCo 仿真 |
| `stop_simulation` | 停止仿真 |
| `reset_simulation` | 重置到初始状态 |
| `pause_simulation` | 暂停物理 |
| `resume_simulation` | 恢复物理 |

### 控制工具

| 工具 | 描述 |
|------|-------------|
| `set_joint_positions` | 设置关节位置 |
| `apply_control` | 应用原始控制值 |
| `get_simulation_time` | 获取仿真时间 |

## 可用资源

| 资源 | 描述 |
|----------|-------------|
| `mujoco://{robot_id}/status` | 仿真状态, 身体位置 |
| `mujoco://{robot_id}/joints` | 关节限制和信息 |
| `mujoco://simulations` | 所有活动仿真 |

## 架构

```
unitree_mujoco_mcp_server.py
├── SDK_METADATA        — 仿真器版本和信息
├── SimState            — 仿真状态数据类
├── StateBuffer         — 线程安全状态缓冲区
├── UnitreeMuJoCoSim    — MuJoCo 仿真管理器
│   ├── load_model()    — 加载 MJCF
│   ├── start()         — 启动仿真线程
│   ├── _simulation_loop() — 物理循环
│   └── set_joint_positions() — 控制接口
├── robot_configs.py    — 机器人配置
└── MCP Tools           — FastMCP 工具定义
```

## Sim-to-Real 开发

此仿真器专为 sim-to-real 迁移设计:

1. **在仿真中开发**: 在 MuJoCo 中安全测试控制器
2. **用 SDK 验证**: 使用与 unitree_sdk2 相同的 API
3. **部署到真实机器人**: 将验证的代码转移到物理机器人

示例工作流:
```python
# 仿真开发
start_simulation(robot_id="go2", render=True)
# ... 开发和测试控制器 ...

# 真实机器人部署 (使用 unitree-sdk2-mcp)
connect_robot(robot_id="go2", domain_id=0)
# ... 相同的控制器代码 ...
```

## 依赖

- Python 3.10+
- `mcp[fastmcp]` — MCP 框架
- `mujoco>=3.0.0` — 物理仿真
- `numpy>=1.24.0` — 数值计算
- `unitree_mujoco` — 机器人 MJCF 模型 (外部)

## 参考

- [Unitree MuJoCo GitHub](https://github.com/unitreerobotics/unitree_mujoco)
- [MuJoCo Documentation](https://mujoco.readthedocs.io/)
- [Unitree SDK2](https://github.com/unitreerobotics/unitree_sdk2)
- [MCP Protocol](https://modelcontextprotocol.io/)

## 许可证

MIT License — See [LICENSE](LICENSE)

## 属于 ROSClaw

- [rosclaw](https://github.com/ros-claw/rosclaw) — 核心框架
- [unitree-sdk2-mcp](https://github.com/ros-claw/unitree-sdk2-mcp) — 真实机器人控制
- [unitree-mujoco-mcp](https://github.com/ros-claw/unitree-mujoco-mcp) — 仿真 (本仓库)

---

**由 ROSClaw SDK-to-MCP 转换器生成**

*仿真器: MuJoCo | 基于: unitree_mujoco | 机器人: G1, Go2, Go2w, H1, H2, B2, B2w, A2, R1*

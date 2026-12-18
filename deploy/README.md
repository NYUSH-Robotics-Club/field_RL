# RM Sim V1.3 部署与回滚

多人开房、免 SSH 邀请和 HTTPS 代理请看[多人训练室连接指南](../docs/multiplayer-access.md)。只参加训练的队员也可以看[浏览器连接和 Mac 启动](client/README.md)。同一间房只启动一个服务。所有队员通过浏览器加入，队员切换场地或阵容会重开本局。更新前先保存需要保留的录像，通知已入座的队员退出。

## Ubuntu 用户服务

在有用户级 systemd 会话的 Ubuntu 主机上，以普通用户操作。需要 Git、Bash、tar、curl、flock、python3、[uv](https://docs.astral.sh/uv/getting-started/installation/) 和可用的 EGL 运行环境。为支持在线刷写 WASM，请确保用户服务能找到 Node.js，可通过环境变量 `NODE` 指定可执行文件的绝对路径。以下命令适用于新安装。已有仓库直接在其根目录运行最后一行，脚本发布本地 **HEAD** 的已提交文件。

```sh
git clone --branch v1.3 https://github.com/NYUSH-Robotics-Club/field_RL.git ~/rm-sim
cd ~/rm-sim
bash deploy/server/deploy-ubuntu.sh
```

[发布脚本](server/deploy-ubuntu.sh) 在 `~/.local/share/rm-sim/releases/` 创建带提交号的独立目录，使用锁文件安装 Python 3.12 环境，执行混编与导航隔离测试。通过后切换用户服务，核对运行目录与 `/api/status`，失败则尝试恢复切换前的配置与运行状态。默认仅监听本机，使用 UL3 混编和端口 8765。

| 位置 | 用途 |
|---|---|
| [基础服务模板](server/rm-sim.service.example) | 仅在用户没有 `~/.config/systemd/user/rm-sim.service` 时安装。已有基础服务须保留模板中的环境和会话设置 |
| [覆盖配置模板](server/rm-sim-override.conf.example) | 脚本将 `@RELEASE@` 替换为目录名，写入 `rm-sim.service.d/zz-rm-sim-release.conf`。保留旧配置，若另有排序更晚的覆盖文件，请用 `systemctl --user cat rm-sim` 在本机核对 |
| `~/.local/share/rm-sim/recordings/` | 各版本共用。发布和回滚保留原文件，同一阵容再次录制会覆盖上一段，重要录像请另存 |
| `~/.local/share/rm-sim/config.*` | 切换前的服务文件备份，仅保存在服务器本机 |
| `deploy/install-user.sh`、`launch.sh`、`rm-sim.service` | 第一代直接从工作区运行的桌面安装方式。使用发布脚本后无需重复安装 |

```sh
systemctl --user status rm-sim
curl --noproxy '*' -fsS http://127.0.0.1:8765/api/status
journalctl --user -u rm-sim -n 50
```

如需登录后启动，新安装可执行 `systemctl --user enable rm-sim.service`。旧服务若缺少 `[Install]`，可运行 `systemctl --user add-wants default.target rm-sim.service`。停服用 `systemctl --user stop rm-sim`。

### UC 资源预取

UL3 无需额外场地下载。首次进入 UC 会联网获取约 34 MiB 的固定版本资源。为避免在训练时等待，部署后可在**当前发布目录**预取。每个新版本各自缓存。开发机从仓库根目录执行下面的 Python 命令，Mac 将环境名换为 `.venv-Darwin`。

```sh
cd "$(systemctl --user show rm-sim.service -p WorkingDirectory --value)"
.venv-Linux/bin/python -B -c 'from tools.scene import reference; reference()'
```

### 回滚 Ubuntu 版本

在仓库根目录列出历史版本，选择此前成功上线且含 `.prepared` 的完整目录名。脚本复用该版本的独立环境，不重新拉取代码。旧版手工部署的目录不适用此命令。

```sh
ls -1dt "$HOME"/.local/share/rm-sim/releases/*/
read -r -p '输入旧版目录名（不含路径） ' release
bash deploy/server/deploy-ubuntu.sh --rollback "$release"
curl --noproxy '*' -fsS http://127.0.0.1:8765/api/status
```

首次从旧服务迁移时，若要切回原配置，可将脚本新增的 `zz-rm-sim-release.conf` 移到配置目录外，执行 `systemctl --user daemon-reload` 和 `systemctl --user restart rm-sim`。旧版可能无法读取新版录像，回滚不会转换录像格式。

## Mac 与远程浏览器

- **Mac 本地服务**　在根目录执行 `UV_PROJECT_ENVIRONMENT=.venv-Darwin uv sync --locked --python 3.12`，双击 [start-local-sim.command](client/start-local-sim.command)。首次创建用户 plist，后续复用。路径变更和回滚见[客户端指南](client/README.md)。
- **远程连接**　保持 Ubuntu 服务仅监听本机，在客户端运行 `ssh -N -L 127.0.0.1:18765:127.0.0.1:8765 lenovo-ubuntu`，浏览器打开 <http://127.0.0.1:18765/>。将别名换成自己的 SSH 主机配置。
- **可信局域网**　已有单机授权脚本 [peer.sh](peer.sh) 和 [Mac 双窗口工具](mac-pair/) 仍可用。临时多人房可运行 `sh start.sh --lan --field ul3 --profile mixed --port 8766`，仅私下分享终端给出的完整加入链接。局域网 HTTP 未加密，请勿把链接、密钥或本机服务文件提交到 Git。

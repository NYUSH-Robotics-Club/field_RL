# 队员连接与 macOS 本地服务

## 加入队友的房间

1. 拿到房主提供的临时局域网链接后，在同一可信网络的浏览器中打开完整链接，保留末尾的加入信息。无需安装 Python。请勿将链接写进文档或截图。
2. 若服务器只开放本机访问，有 SSH 权限的队员可以在终端运行下列命令。把 `lenovo-ubuntu` 换成自己的主机别名，保持终端开启，访问 <http://127.0.0.1:18765/>。用 Ctrl+C 关闭隧道。

   ```sh
   ssh -o ExitOnForwardFailure=yes -N -L 127.0.0.1:18765:127.0.0.1:8765 lenovo-ubuntu
   ```

3. 按 **C** 查看席位，选择空座或观战。第一次加入的人会成为房主。遇到旧页面，先刷新再检查房间版本。

旧版 Mac 直连入口 `RM_SIM_SSH=lenovo-ubuntu ./connect-mac.command` 要求服务端仓库位于 `~/rm-sim`，SSH 主机名解析为局域网 IPv4。它会改写单台工作站授权，必要时重启房间。仅在房主同意时使用。在服务器执行 `sh deploy/peer.sh --local` 可恢复本机模式。

## 在 Mac 上自己开房

从仓库根目录执行。先安装 [uv](https://docs.astral.sh/uv/getting-started/installation/)。下列方式任选一种，避免同一端口重复启动。

**临时运行**　执行 `sh start.sh --field ul3 --profile mixed --open`，浏览器打开 <http://127.0.0.1:8765/>。关闭服务用 Ctrl+C。默认录像位于仓库的 `recordings/`。

**后台服务**　先初始化环境，再双击 [start-local-sim.command](start-local-sim.command) 或从终端启动。

```sh
UV_PROJECT_ENVIRONMENT=.venv-Darwin uv sync --locked --python 3.12
./deploy/client/start-local-sim.command
```

启动器依据 [launchd 模板](org.nyush.rm-sim.local.plist.example) 生成当前用户的配置，检查服务后打开浏览器。配置、`logs/` 和 `recordings/` 位于 `~/Library/Application Support/NYUSH-RM-Sim/`。关闭浏览器会保留后台服务。下次登录可再次双击启动器。

已有配置时默认沿用原路径。切换版本或使用其他仓库、虚拟环境时，先同步对应版本的依赖，再明确执行更新。下面两项路径可分别替换，指定虚拟环境根目录即可。

```sh
RM_SIM_REPO="$PWD" RM_SIM_VENV="$PWD/.venv-Darwin" ./deploy/client/start-local-sim.command --update
curl --noproxy '*' -fsS http://127.0.0.1:8765/api/status
```

更新会备份原 plist 并重新加载服务。若需回滚，在仍保留的旧版仓库和环境中重新执行上面的更新命令，或先停服，将对应的 `.plist.bak-时间戳` 备份复制回原 `.plist` 文件后双击启动器。备份只记录路径，原目录与环境必须仍然可用。

```sh
# 查看日志
tail -n 50 "$HOME/Library/Application Support/NYUSH-RM-Sim/logs/local-error.log"
# 停止并卸载本次登录的服务
launchctl bootout "gui/$(id -u)/org.nyush.rm-sim.local"
```

启动超时先检查 8765 是否已有进程占用，再查看日志。服务器发布及 UC 资源预取见[部署指南](../README.md)。

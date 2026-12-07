# 协议栈来源

`src/can/`、`src/net/`、`src/uds/`、`src/nvm/`、`src/util/crc32.*`、
`src/app/node_health.*` 来自 [can-node](https://github.com/Dik-910/can-node)
的 **25a6b36**，未做修改，便于与本仓库的 BMS 业务层解耦。

参数区（`src/nvm/`）也是同步过来的：双页交替、掉电回退、CRC 校验这些行为
只有在同一份实现上才谈得上一致。本仓库自己的部分只有 `src/app/bms_persist.*`
——它决定存什么，不决定怎么存。

## 未抽成公共库的原因

两种做法都可以，这里选了复制：

- **复制**：两个仓库各自能独立构建、跑 CI、单独发给别人看；
  代价是改了协议栈要同步两处。
- **submodule / 独立包**：不重复，但克隆要 `--recursive`，
  CI 和"别人拿到仓库能不能直接编译"都多一层依赖。

这个项目更看重"单仓库可独立构建"，所以复制，并在
`tools/sync_stack.sh` 里写明同步方式。

## 同步

```bash
cd ~/work
bash bms-node/tools/sync_stack.sh
```

脚本会从 can-node 重新拷贝这几个文件，并更新本文的 commit 号。
同步后必须重跑 `make test` —— 协议栈的行为属于 BMS 节点的地基，
升级它等于换了地基。

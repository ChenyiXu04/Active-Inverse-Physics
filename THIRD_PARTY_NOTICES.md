# 第三方与用户提供资源

## Meta-World 3.1.1

`assets/metaworld/` 中的抽屉原始 XML 与 STL 来自用户提供的 Meta-World 3.1.1 本地分发。只复制实验加载所需的依赖文件，文件内容保持原样。上游分发的 MIT 许可证已随附在 `assets/metaworld/LICENSE`，版权主体为 Meta-World Team。

## Astribot 机器人与接口

`assets/astribot/` 复制本次用户提供的 `faucet_twin/robot/`：机器人 XML、18 个 STL 网格，以及控制、相机、触觉和接触载荷接口。复制时不更改内容；文件哈希见 `ASSET_MANIFEST.json`。该来源目录未附单独 LICENSE 文件，因此这里记录来源，不为这些文件另行声明授权条款或声称其采用 Meta-World 的 MIT 许可证。

## 实验代码与数据

`experiments/drawer_open/` 为此次实验产生的实现与必要参考数据。仓库版调整了资源路径、运行目录、跨平台字体回退，增加一键复现入口和覆盖保护；冻结模型和原始资产不因此重新拟合。相机数据内的本机文件路径已改为运行目录内的相对路径。

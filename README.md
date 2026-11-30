# baiyimo

universal

---

# 交互式网页作品集

这个仓库收录五件可在浏览器里打开的交互式网页。它们彼此独立，没有共同的构建步骤。

| 目录 | 作品 |
| --- | --- |
| [c919-interactive-teardown](c919-interactive-teardown/) | C919 交互式 3D 拆解 |
| [classroom-dusk-3d](classroom-dusk-3d/) | 教室·黄昏窗影 交互式 3D 场景 |
| [gesture-3d-interaction](gesture-3d-interaction/) | 手势识别 3D 交互体验 |
| [ai-evolution-archive](ai-evolution-archive/) | AI 演进档案 |
| [zhengzhou-financial-island](zhengzhou-financial-island/) | 郑州金融岛三维体块模型 |

## 如何打开

进入对应目录，用浏览器打开 `index.html`。

- `c919-interactive-teardown` 与 `ai-evolution-archive` 不依赖外部脚本，可直接离线打开。
- `classroom-dusk-3d` 需要能访问 jsDelivr，以加载 Three.js。
- `gesture-3d-interaction` 需要能访问 unpkg / jsDelivr，并允许网页使用摄像头。
- `zhengzhou-financial-island` 不依赖外网脚本，但页面以 ES module 读取 GLB。直接用 `file://` 打开时，浏览器通常会拦截脚本和模型，需要在该目录启动本地静态服务后再访问。

各目录下的 README 有更具体的说明。

# 郑州金融岛三维体块模型

郑州金融岛（龙湖金融岛）的三维体块模型，按真实米制比例搭建。页面标题为「郑州金融岛 · 三维体块模型」。可以拖拽旋转、滚轮缩放、右键平移。界面提供俯视、东南斜视、西北斜视、近景四个视角，右上角罗盘指向正北。

这是北龙湖中央的椭圆岛屿，不是南侧如意湖里的郑东新区 CBD。二者同属黑川纪章郑东新区概念规划中的「如意」形态，由约 3.7 km 的南北运河相连，但是两个独立地段。千玺广场、河南艺术中心、会展中心距本岛约 3.7 km，不在本模型范围之内。

## 如何打开

在本目录启动本地静态服务后，用浏览器打开 `index.html`。例如：

```bash
python3 -m http.server
```

然后访问提示中的地址。Three.js r160、OrbitControls 和 GLTFLoader 已放在 `vendor/`，不需要外网。页面以 ES module 读取同目录的 `zhengzhou-financial-island.glb`。直接用 `file://` 打开时，浏览器通常会拦截脚本和模型，场景加载不出来。

## 文件

- `index.html`：离线三维查看器
- `vendor/`：three.js r160 及加载器
- `zhengzhou-financial-island.glb`：体块模型，查看器读取这一份
- `zhengzhou-financial-island.blend`：Blender 源文件
- `generate_financial_island.py`：在 Blender 4.5 中后台运行可完整重建
- `renders/`：俯视、东南斜视、西北斜视、岛上近景四张 1920×1080 预览，供查看效果，不被页面引用
- `data/`：由 OpenStreetMap 提取的岸线与模型源数据
- `research/`：规划参考图
- `NOTES.md`：尺度、来源与准确度的完整说明

## 尺度与准确度

官方方案：内环 20 栋、高 60 m；外环 22 栋、高 100 m；沿湖商业 21 m。岛屿面积约 1.07 km²。龙湖与东西两岛岸线来自 OpenStreetMap。OSM 上没有轮廓的塔楼，按双环轨迹、官方栋数和卫星影像上的疏密补成矩形体块，不编造名称。

更细的对照、近似项和资料来源见 `NOTES.md`。

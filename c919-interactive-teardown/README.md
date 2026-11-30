# C919 交互式 3D 拆解

用 Three.js 在浏览器里程序化搭建的 C919 客机模型。页面标题为「C919 交互式 3D 拆解 / INTERACTIVE 3D TEARDOWN」。可以旋转、缩放，并用拆解系数把机身、机翼、尾翼、发动机等部件分开查看，右侧有部件说明。

模型由圆柱、拉伸体等几何体在页面里生成，不依赖外部模型文件。

## 如何打开

用浏览器直接打开本目录下的 `index.html` 即可。这一份是独立完整版，已把 Three.js、OrbitControls、RoomEnvironment 和 GSAP 内联进同一个文件，不需要联网。

同目录还有一份拆分版：

- `c919.html`：页面与主程序
- `three.min.js`、`OrbitControls.js`、`RoomEnvironment.js`、`gsap.min.js`：打开 `c919.html` 时需要放在同一目录

两份页面功能对应，优先使用 `index.html`。

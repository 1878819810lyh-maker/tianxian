MuJoCo 完整工程包

目录结构：
- backframe_full_pose.xml
- meshes/

使用方法：
1. 解压整个压缩包
2. 进入解压后的目录
3. 用 MuJoCo 打开 backframe_full_pose.xml

说明：
- 该版本支持整体自由位姿调整（freejoint）
- 含地板碰撞，不会直接穿地板
- STL 作为显示网格
- 使用透明 box 作为简化碰撞体，先保证稳定显示和基本接触

若仍出现问题：
- 检查 XML 与 meshes 是否在同一目录层级
- 检查你的 MuJoCo 版本是否支持当前 XML

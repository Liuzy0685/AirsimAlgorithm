# 城市GLB地图接入记录（2026-11-30）

可以先安排新地图接入、地面检查和单机测试。此前五机首次控制前的权威状态就绪问题、部分清理恢复问题仍未修复，必须保留为正式五机验收的前置条件。

## 已完成

| 模型 | 本地接入结果 | 运行验证 |
| --- | --- | --- |
| modular_low_poly_city | 原GLB直接导入，1748个静态网格、3734个导入Actor；独立关卡已保存 | AirSim RPC、递增状态、稳定地面接触与LiDAR地面读取通过；未起飞 |
| procedural_city_7 | 本地兼容副本导入，113个静态网格、121个导入Actor；独立关卡已保存 | 尚未验证运行时出生位置、地面和LiDAR；未起飞 |

模型基本数据：低模城市3,675,348字节、31,688个三角面、59个材质、无内嵌纹理；Procedural城市100,388,392字节、645,083个三角面、51个材质、81张纹理。低模城市几何较少但Actor较多，不能仅凭三角面数量保证性能。

GLB是场景模型，需要导入UE生成关卡；不是可直接替换AirSim `.umap` 的文件。UE4.27导入尺度按glTF名义米到UE厘米设为100，实际建筑/道路比例仍需场景核验。本地导入AABB约为低模城市178×136.5m、高64.46m，Procedural城市477.07×265.11m、高162.99m；这是模型几何尺寸，不是实测真实城市比例。

## 本地工程和资源

- 独立工程：`D:\30817\Adrone\Map\CityAirSimSandbox\Blocks.uproject`。
- 低模关卡：`/Game/CityMaps/ModularLowPolyCity`。
- Procedural关卡：`/Game/CityMaps/ProceduralCity7`。
- 开启Python、EditorScriptingUtilities、Datasmith/GLTF导入插件；仅在副本修正GameMode为 `/Script/AirSim.AirSimGameMode`，默认打开低模关卡。
- 所有导入静态网格配置Complex As Simple；这是碰撞配置，不能代替逐区域的实际碰撞检查。
- 原 `D:\30817\Adrone\blocks` 的Content、Config和uproject共22份文件逐项哈希一致，未改原验收工程。

原始Procedural模型在路沿材质 `CityGen_Curb` 的法线贴图使用UV2，触发UE4.27 `TexCoord < 2`断言。本地派生文件 `Map\Derived\procedural_city_7_ue427.glb` 仅去除该材质的normalTexture绑定；几何/纹理二进制块、顶点、变换及其余材质保留，原GLB未修改。导入器仍警告不支持 `KHR_materials_transmission`，不宣称玻璃材质已完整还原。失败日志保留。

首次低模运行因原复制配置引用不存在的BlocksGameMode而未启动AirSim RPC，未创建飞控会话，已正常关闭。修正副本GameMode后第二次地面读取通过：最后5个样本均状态时间递增、SDK落地、速度0、API关闭，LiDAR分别8836/8825/8690/8690/8659点；地面 `Object_30`，一致碰撞时间、NED法线约(0,0,-1)、穿透0。仅执行读取及正常退出，不获取API、不武装、不发送飞行命令；实例已退出。准备脚本的路径语法和Python反射调用失败也保留在原日志中，不计为地图通过。

## 下一步接入飞行和前端

1. 对选定区域检查道路/墙体/建筑碰撞及出生点，登记经过核验的地面对象。`Object_30`目前不在原飞行地面名单，不能关闭门控或泛化放行所有Object对象。
2. 建立新地图专属manifest，记录资产及依赖SHA、PlayerStart、世界NED转换、范围、经过确认的起终点与障碍覆盖边界；不把整座城市渲染AABB当作实心障碍，也不把空白当自由空间。
3. 用新地图专属配置从单机短程开始，再做双机；此前共享FlyingExampleMap的settings/YAML不覆盖。五机仍需先修复既有启动和恢复问题。
4. 前端通过后端地图/能力接口切换新配置；已有实时LiDAR点云仍可复用，但本次尚未验证城市地图在网页中的坐标叠加、点选终点或渲染负载。

当前GLB仅定义仿真环境。是否给算法提供已知障碍地图是另一个选择，接入城市模型不要求把局部LiDAR避障改成已知地图规划。

## 复现与证据

`artifacts/city_glb_intake/2026-11-30/` 保存模型元数据、原/派生文件SHA、导入报告、地面RPC记录、日志及脚本。模型、派生GLB与UE资产仅保留本地，没有随本次记录上传。

元数据注明：Modular Low Poly City作者 [mlkjaffer](https://sketchfab.com/mlkjaffer)，[模型页](https://sketchfab.com/3d-models/modular-low-poly-city-25aa718e35ce4953bb7cc76a5ab95430)，CC-BY-4.0；Procedural City 7作者 [abhayexe](https://sketchfab.com/abhayexe)，[模型页](https://sketchfab.com/3d-models/procedural-city-7-2476727ac8594127a081808c15fcb954)，元数据标注Sketchfab Standard。此处记录文件自带元数据，不推断额外授权。

参考：[UE4.27 glTF导入尺度](https://dev.epicgames.com/documentation/en-us/unreal-engine/python-api/class/GLTFImportOptions?application_version=4.27)、[Datasmith场景脚本导入](https://dev.epicgames.com/documentation/en-us/unreal-engine/python-api/class/DatasmithSceneElement?application_version=4.27)。

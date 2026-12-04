# 城市模型接入：地面验证

详见 `docs/city_glb_maps_20261130.md`。两张模型已在独立工程导入保存；低模城市通过真实AirSim地面状态/LiDAR读取，Procedural城市仅完成兼容副本导入。没有飞行验收，没有修改原Blocks工程或现有安全门控。

`verified_summary.json`、`models.json`、`world_bounds.json`、`procedural_material_compatibility.json` 为摘要和来源；`evidence.zip` 保存完整脚本、导入/失败日志、Actor包围盒及真实地面点云样本。GLB、派生GLB、纹理和UE资产未上传。`manifest.json`记录归档及逐文件SHA256，ZIP CRC已检查。

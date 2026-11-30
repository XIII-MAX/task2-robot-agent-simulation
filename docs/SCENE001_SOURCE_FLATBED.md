# scene_001 原场景平板车碰撞验证

在 30914 的 ATLAS 场景列表选择「scene_001 · 原场景平板车碰撞验证」。该场景保留原始 3DGS 外观、道路网格和空地巡检，并将东侧已停放的红色平板车作为静态碰撞对象加入 Isaac Sim。

车头与货斗通过两个已配准的重建视角选出，使用已部署 3DGS 对应的 PLY 点拟合两个有朝向的碰撞盒。USD 资产的路径为 `/World/SourceObjects/EastFlatbed`。场景另有原始 PLY、派生 PLY、两个重建视角和 USD 各自的 SHA-256 记录。碰撞几何是约化代理，场景的真实米制比例和车辆尺寸仍需现场标定。

原生验证比较同一坐标有无碰撞代理的情况。加入代理后，射线分别命中车头和货斗，受重力下落的测试块稳定停在车头碰撞面。该车位于已验收的地面巡检网格之外。本场景验证静态接触，抓放试点仍可从独立的零件周转盒场景启动。

源资料和验证结果位于 `/home/dataset-assist-0/runtime/atlas-scene001-source-objects`。可用 `tools_v8.prepare_scene001_flatbed` 复现资产，用 `tools_v8.verify_scene001_flatbed` 复查 PhysX 射线和接触。

# CRA-373 減面網格來源紀錄（自動產生，勿手改）

- 產生：2026-10-01T15:12:24，`python -m can_control.hmi.build_assets`，VTK 9.5.2
- 來源（唯讀，repo 外）：`/home/ben.chang@dexmart.local/桌面/Dexmart/tech file/機器狗/中狗/02_URDF_模擬/CRA373_isaacsim`
- `cra373.urdf`：逐 byte 複製，SHA-256 `e24b80bbb38b8343bd14536a3b628ff20fb272b60a16999a7d9cd5004e175f38`（複製後重算相同）
- 方法：`vtkSTLReader`（合併重合點）→ `vtkQuadricDecimation`（`VolumePreservationOn`，`TargetReduction = 1 - 目標/原始`）→ `vtkSTLWriter` 二進位。腳掌不減面。
- 目標三角形數：{'base_link': 20000, 'hip': 4000, 'thigh': 4500, 'calf': 2000, 'foot': 0}
- 合計：530757 → 65003 個三角形；減面後網格 3.25 MB；總耗時 8.9 秒
- 保真檢查：外框最大差（mm）；開放邊／非流形邊數（`vtkFeatureEdges`）原始 → 減面後。原始網格本身已有開放邊與非流形邊（CAD 匯出），不是減面造成的。
- 這些是 CAD／模擬網格的顯示用副本，不是硬體量測。

| 檔案 | 原始 SHA-256 | 原始 bytes | 原始三角形 | 減面後三角形 | 減面後 bytes | 外框差 mm | 開放邊 | 非流形邊 | 秒 |
|---|---|---:|---:|---:|---:|---:|---|---|---:|
| `meshes/base_link.stl` | `58cd4211dfcfcada9f3cb42af1df013dbc9f8909924cc389bce73f59e11fe4d6` | 8984334 | 179685 | 20000 | 1000084 | 0.13 | 325→66 | 637→296 | 3.25 |
| `meshes/RR_hip.stl` | `ec28b36b9b230985aef036faf9c83af5ef51e43509379c45f90afd0329a9842c` | 1809884 | 36196 | 4000 | 200084 | 0.15 | 6→3 | 306→66 | 0.42 |
| `meshes/FR_hip.stl` | `dec67688514031a4eb82d9c26038f5b95da52e963e8c12ac69b705525f8a1689` | 1809884 | 36196 | 3999 | 200034 | 0.12 | 6→3 | 306→71 | 0.41 |
| `meshes/RL_hip.stl` | `e1bb26e22d95849170c9f02d5a919dbd8cb63dd7cb91b49ba8df60659dfdac91` | 1809884 | 36196 | 3999 | 200034 | 0.15 | 6→3 | 306→72 | 0.42 |
| `meshes/FL_hip.stl` | `88cdfe833c41eb79a7335e55df598b2c31f3df3edcecee5082000c48b2f046cd` | 1809884 | 36196 | 4000 | 200084 | 0.12 | 6→6 | 306→73 | 0.42 |
| `meshes/RR_thigh.stl` | `f34c3c4a7dccc0f7942e4f712312e998ed1fa77cf089d3245635b386833c09e9` | 2129684 | 42592 | 4499 | 225034 | 0.17 | 0→0 | 2850→152 | 0.50 |
| `meshes/FR_thigh.stl` | `f34c3c4a7dccc0f7942e4f712312e998ed1fa77cf089d3245635b386833c09e9` | 2129684 | 42592 | 4499 | 225034 | 0.17 | 0→0 | 2850→152 | 0.48 |
| `meshes/RL_thigh.stl` | `65cac609cb915a894073f29c3c015011896fbfddb92fb31922e69fa71aa82e80` | 2129684 | 42592 | 4499 | 225034 | 0.17 | 0→0 | 2870→148 | 0.58 |
| `meshes/FL_thigh.stl` | `70534cb1367961990e30b81202bfbbc600f392c44a866194eaa0e2e7f904394f` | 2129684 | 42592 | 4500 | 225084 | 0.23 | 0→0 | 2850→144 | 0.50 |
| `meshes/RR_calf.stl` | `f8b71aa2fe4851956d1c49adbda76e502e0cfaf898cdf5f793163e81a032623c` | 411484 | 8228 | 2000 | 100084 | 0.00 | 0→0 | 0→0 | 0.10 |
| `meshes/FR_calf.stl` | `f8b71aa2fe4851956d1c49adbda76e502e0cfaf898cdf5f793163e81a032623c` | 411484 | 8228 | 2000 | 100084 | 0.00 | 0→0 | 0→0 | 0.09 |
| `meshes/RL_calf.stl` | `3dcf0a3b5b1114a4ab08ba8ccde41fd8d9e47cfa42b15fe72d02dcd7586059da` | 411484 | 8228 | 2000 | 100084 | 0.00 | 0→0 | 0→0 | 0.10 |
| `meshes/FL_calf.stl` | `f8e64595c54349cdd0f215dfa054fbd14b905d4a2157970693191e65b0ed84ac` | 411484 | 8228 | 2000 | 100084 | 0.00 | 0→0 | 0→0 | 0.08 |
| `meshes/RR_foot.stl` | `d7ad813e3e726ac127478958989b9a2e9b3777a1f3846a7449fcd07301ee71ed` | 37684 | 752 | 752 | 37684 | 0.00 | 0→0 | 0→0 | 0.01 |
| `meshes/FR_foot.stl` | `d7ad813e3e726ac127478958989b9a2e9b3777a1f3846a7449fcd07301ee71ed` | 37684 | 752 | 752 | 37684 | 0.00 | 0→0 | 0→0 | 0.01 |
| `meshes/RL_foot.stl` | `da73ff71d70452438b4b590c225adfb0b4a3fad383ae214378be296a3e7ed356` | 37684 | 752 | 752 | 37684 | 0.00 | 0→0 | 0→0 | 0.01 |
| `meshes/FL_foot.stl` | `1f0d402bce775c20f0347002ee7d320d935e63c652e3782015507d76db787a9c` | 37684 | 752 | 752 | 37684 | 0.00 | 0→0 | 0→0 | 0.01 |

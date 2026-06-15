# G1 官方模型文件

官方 G1 URDF/MJCF 文件位于 Unitree 官方仓库：

- `unitreerobotics/unitree_rl_gym/resources/robots/g1_description`

当前项目默认使用带 Inspire hand 的 DFQ 模型：

```text
g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf
```

这个模型的 root link 是 `pelvis`，左右灵巧手基座 link 分别是：

```text
L_hand_base_link
R_hand_base_link
```

如果你改用纯 29DOF 模型，需要同步修改 launch 中的默认 `urdf_path` 和左右末端 frame。

"""策略這一層用到的關節資料：順序和關節範圍。

關節順序 = kid_policy_core.LEG_JOINTS = 馬達 ID 10~21 = v6.2 訓練時動作 / 觀測的順序（env.yaml preserve_order: true）。
零點、方向、刻度換算在 rl_driver_node.py 的 LEG_JOINTS（driver 那一層），這裡全部用弧度。
"""

from __future__ import annotations

import numpy as np

from . import kid_policy_core as core

# 關節範圍 [rad]：取自 URDF（kid_mj.urdf）
URDF_LIMITS = {
    "Lhip_jointJoint": (-0.8383, 0.4211), "LassJoint": (-0.3137, 0.3137),
    "LthightJoint": (-2.0501, 0.6481), "LcalvesJoint": (-1.6390, 2.3171),
    "LankleJoint": (-1.6452, 1.8201), "Lsoles_of_feetJoint": (-1.0807, 1.0807),
    "Rhip_jointJoint": (-0.4211, 0.8506), "RassJoint": (-0.3137, 0.3137),
    "RthightJoint": (-2.0532, 0.6450), "RcalvesJoint": (-1.6390, 2.3171),
    "RankleJoint": (-1.6452, 1.8201), "Rsoles_of_feetJoint": (-1.0807, 1.0807),
}


class JointLimits:
    def __init__(self, margin: float = 0.02):
        self.names = list(core.LEG_JOINTS)
        lim = np.array([URDF_LIMITS[n] for n in self.names])
        self.lower = lim[:, 0] + margin
        self.upper = lim[:, 1] - margin

    def clamp(self, q) -> np.ndarray:
        return np.clip(q, self.lower, self.upper)

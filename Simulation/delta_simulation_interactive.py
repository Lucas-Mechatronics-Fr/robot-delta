"""
Simulation interactive du robot delta
======================================

Ajoute une jauge (slider) par moteur, chacune allant de THETA_MIN a THETA_MAX
(parametres definis dans delta_robot_simulation.py). Deplacer une jauge met a
jour en temps reel la pose du robot et la position du end effector, calculee
par cinematique directe via trilateration (cf. forward_kinematics_trilateration
ci-dessous : la version fsolve() de delta_robot_simulation.py ne converge pas
de maniere fiable sur toute la plage angulaire, elle decroche au-dela d'environ
50-55 deg sur un axe isole).

Utilise les parametres geometriques par defaut du script principal -- a
remplacer une fois le robot physique construit.
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider

from delta_robot_simulation import (
    L1, L2, Re, PHI, THETA_MIN, THETA_MAX,
    _elbow_position, plot_robot_pose,
)

THETA_MIN_DEG = np.rad2deg(THETA_MIN)
THETA_MAX_DEG = np.rad2deg(THETA_MAX)
THETA_HOME_DEG = 0.0

REACH = L1 + L2


def forward_kinematics_trilateration(thetas):
    """Position 3D de l'effecteur par intersection de 3 spheres (trilateration).

    Repose sur le meme modele geometrique que inverse_kinematics/forward_kinematics
    (bras superieur rigide + avant-bras de longueur L2 relie a l'effecteur via un
    decalage radial Re), mais resout le systeme de facon fermee et robuste plutot
    que par iteration numerique (fsolve).
    """
    V = []
    for i in range(3):
        elbow = _elbow_position(thetas[i], PHI[i])
        V.append(elbow - np.array([Re * np.cos(PHI[i]), Re * np.sin(PHI[i]), 0.0]))
    V0, V1, V2 = V

    ex = V1 - V0
    d = np.linalg.norm(ex)
    ex = ex / d
    t = V2 - V0
    i_ = np.dot(ex, t)
    ey = t - i_ * ex
    ey_norm = np.linalg.norm(ey)
    if d < 1e-9 or ey_norm < 1e-9:
        return None
    ey = ey / ey_norm
    ez = np.cross(ex, ey)
    j_ = np.dot(ey, t)

    x = d / 2.0
    y = (i_**2 + j_**2) / (2.0 * j_) - (i_ / j_) * x
    z_sq = L2**2 - x**2 - y**2
    if z_sq < 0:
        return None
    z = np.sqrt(z_sq)

    p_plus = V0 + x * ex + y * ey + z * ez
    p_minus = V0 + x * ex + y * ey - z * ez
    # branche "coude bas" : effecteur sous la base (Z global le plus negatif)
    return p_plus if p_plus[2] < p_minus[2] else p_minus


def run():
    thetas_deg = [THETA_HOME_DEG, THETA_HOME_DEG, THETA_HOME_DEG]

    fig = plt.figure(figsize=(9, 8))
    ax = fig.add_axes([0.05, 0.32, 0.9, 0.63], projection='3d')

    def redraw():
        ax.cla()
        ax.set_xlim(-REACH, REACH)
        ax.set_ylim(-REACH, REACH)
        ax.set_zlim(-REACH * 1.1, 50)
        ax.set_xlabel('X (mm)'); ax.set_ylabel('Y (mm)'); ax.set_zlabel('Z (mm)')

        thetas_rad = np.deg2rad(thetas_deg)
        pos = forward_kinematics_trilateration(thetas_rad)

        if pos is None:
            ax.set_title("Pose non atteignable (spheres disjointes)", fontsize=10)
            fig.canvas.draw_idle()
            return

        ok = plot_robot_pose(ax, *pos, color='tab:blue', alpha=0.9)
        title = f"Effecteur : X={pos[0]:.1f}  Y={pos[1]:.1f}  Z={pos[2]:.1f} mm"
        if not ok:
            title += "  (hors d'atteinte)"
        ax.set_title(title, fontsize=10)
        fig.canvas.draw_idle()

    sliders = []
    slider_rects = [
        [0.2, 0.20, 0.65, 0.03],
        [0.2, 0.13, 0.65, 0.03],
        [0.2, 0.06, 0.65, 0.03],
    ]
    for i in range(3):
        ax_s = fig.add_axes(slider_rects[i])
        s = Slider(
            ax_s, f"Moteur {i + 1} (phi={np.rad2deg(PHI[i]):.0f} deg)",
            THETA_MIN_DEG, THETA_MAX_DEG, valinit=THETA_HOME_DEG,
        )

        def on_change(val, idx=i):
            thetas_deg[idx] = val
            redraw()

        s.on_changed(on_change)
        sliders.append(s)

    redraw()
    plt.show()
    return sliders


if __name__ == "__main__":
    run()

"""
Simulation cinematique d'un robot delta (3 bras)
==================================================

Ce script permet de :
  1. Definir la geometrie du robot (rayons base/effecteur, longueurs des bras)
  2. Calculer la cinematique inverse (position -> angles moteur)
  3. Calculer la cinematique directe (angles moteur -> position), pour verification
  4. Generer une trajectoire (cercle, ligne, points personnalises)
  5. Visualiser le robot en 3D a plusieurs instants de la trajectoire
  6. Tracer les angles moteur en fonction du temps (utile pour le dimensionnement moteur)

Convention geometrique :
  - Origine au centre du plateau fixe (base), Z vers le haut.
  - Rb : rayon base (centre -> articulation moteur), Re : rayon effecteur
  - L1 : longueur bras superieur (entraine par le moteur), L2 : longueur avant-bras
  - theta_i : angle du bras superieur i / horizontale (positif = vers le bas)
  - Les 3 bras sont espaces de 120 deg autour de Z (phi = 0, 120, 240 deg)

A ADAPTER : la section PARAMETRES ci-dessous contient des valeurs d'exemple.
Remplace-les par les dimensions reelles de ton robot.
"""

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from scipy.optimize import fsolve

# ============================================================
# PARAMETRES GEOMETRIQUES (valeurs d'exemple -- a remplacer)
# ============================================================
Rb = 150.0   # mm - rayon base (centre -> articulation moteur)
Re = 50.0    # mm - rayon effecteur (centre plateau mobile -> point d'attache)
L1 = 200.0   # mm - longueur bras superieur (bras moteur)
L2 = 400.0   # mm - longueur avant-bras (tige de parallelogramme)

# Limites angulaires du moteur (optionnel, pour filtrer les poses non
# atteignables mecaniquement). Ajuste selon ta conception.
THETA_MIN = np.deg2rad(-20)
THETA_MAX = np.deg2rad(90)

PHI = np.deg2rad([0.0, 120.0, 240.0])  # orientation des 3 bras autour de Z


# ============================================================
# CINEMATIQUE
# ============================================================
def _local_frame(x, y, z, phi):
    """Exprime P dans le repere du bras i : (radial, tangentiel, z)."""
    radial = x * np.cos(phi) + y * np.sin(phi)
    tangent = -x * np.sin(phi) + y * np.cos(phi)
    return radial, tangent, z


def inverse_kinematics(x, y, z):
    """
    Angles moteur (rad) pour amener l'effecteur en (x, y, z).
    Retourne une liste de 3 valeurs (None si le bras correspondant
    ne peut pas atteindre ce point).
    """
    thetas = []
    for phi in PHI:
        radial, tangent, z_local = _local_frame(x, y, z, phi)
        y0 = radial + Re - Rb        # decalage radial cible / epaule
        z0 = z_local
        v = tangent                  # composante tangentielle (absorbee par l'avant-bras)

        L2_eff_sq = L2**2 - v**2
        if L2_eff_sq < 0:
            thetas.append(None)
            continue

        A, B = y0, -z0
        C = (y0**2 + z0**2 + L1**2 - L2_eff_sq) / (2.0 * L1)
        R = np.hypot(A, B)
        if abs(C) > R:
            thetas.append(None)      # hors d'atteinte
            continue

        theta = np.arctan2(B, A) - np.arccos(C / R)   # branche "coude bas"
        thetas.append(theta)
    return thetas


def _elbow_position(theta, phi):
    """Position 3D du coude (extremite du bras superieur) pour le bras phi."""
    r = Rb + L1 * np.cos(theta)
    return np.array([r * np.cos(phi), r * np.sin(phi), -L1 * np.sin(theta)])


def forward_kinematics(thetas, guess=None):
    """Position (x,y,z) de l'effecteur a partir des 3 angles moteur (rad)."""
    elbows = [_elbow_position(thetas[i], PHI[i]) for i in range(3)]

    def equations(P):
        x, y, z = P
        eqs = []
        for i in range(3):
            ax = x + Re * np.cos(PHI[i])
            ay = y + Re * np.sin(PHI[i])
            eqs.append((ax - elbows[i][0])**2 + (ay - elbows[i][1])**2 + (z - elbows[i][2])**2 - L2**2)
        return eqs

    if guess is None:
        guess = (0.0, 0.0, -(L1 + L2) * 0.7)
    return fsolve(equations, guess)


def is_reachable(x, y, z):
    thetas = inverse_kinematics(x, y, z)
    if any(t is None for t in thetas):
        return False
    return all(THETA_MIN <= t <= THETA_MAX for t in thetas)


# ============================================================
# TRAJECTOIRES
# ============================================================
def trajectory_circle(radius, z, n_points=60, center=(0.0, 0.0)):
    """Trajectoire circulaire dans un plan horizontal a hauteur z."""
    t = np.linspace(0, 2 * np.pi, n_points)
    x = center[0] + radius * np.cos(t)
    y = center[1] + radius * np.sin(t)
    zz = np.full_like(x, z)
    return np.column_stack([x, y, zz])


def trajectory_waypoints(points, n_per_segment=20):
    """Interpole lineairement entre une liste de points [(x,y,z), ...]."""
    points = np.array(points)
    path = []
    for i in range(len(points) - 1):
        seg = np.linspace(points[i], points[i + 1], n_per_segment, endpoint=False)
        path.append(seg)
    path.append(points[-1:])
    return np.vstack(path)


# ============================================================
# VISUALISATION
# ============================================================
def _triangle(radius, z, phis=PHI):
    pts = np.array([[radius * np.cos(p), radius * np.sin(p), z] for p in phis])
    return pts


def plot_robot_pose(ax, x, y, z, color='tab:blue', alpha=1.0, label=None):
    """Dessine la geometrie du robot (base, bras, effecteur) pour une pose donnee."""
    thetas = inverse_kinematics(x, y, z)
    if any(t is None for t in thetas):
        return False

    base_pts = _triangle(Rb, 0.0)
    eff_pts = np.array([[x + Re * np.cos(p), y + Re * np.sin(p), z] for p in PHI])

    # plateau fixe et plateau mobile
    ax.add_collection3d(Poly3DCollection([base_pts], alpha=0.15, facecolor='gray'))
    ax.add_collection3d(Poly3DCollection([eff_pts], alpha=0.25, facecolor=color))

    for i in range(3):
        shoulder = np.array([Rb * np.cos(PHI[i]), Rb * np.sin(PHI[i]), 0.0])
        elbow = _elbow_position(thetas[i], PHI[i])
        attach = eff_pts[i]
        ax.plot(*zip(shoulder, elbow), color=color, alpha=alpha, linewidth=2)
        ax.plot(*zip(elbow, attach), color=color, alpha=alpha * 0.6, linewidth=1.5, linestyle='--')

    ax.scatter(*[x, y, z], color=color, s=25, label=label)
    return True


def visualize_trajectory(path, snapshot_indices=None, savepath=None):
    """Trace la trajectoire et le robot a plusieurs instants choisis."""
    fig = plt.figure(figsize=(14, 6))

    # --- Vue 3D du robot + trajectoire ---
    ax1 = fig.add_subplot(121, projection='3d')
    ax1.plot(path[:, 0], path[:, 1], path[:, 2], color='black', linewidth=1, label='trajectoire')

    if snapshot_indices is None:
        snapshot_indices = np.linspace(0, len(path) - 1, 4).astype(int)

    colors = plt.cm.viridis(np.linspace(0, 1, len(snapshot_indices)))
    n_unreachable = 0
    for idx, c in zip(snapshot_indices, colors):
        x, y, z = path[idx]
        ok = plot_robot_pose(ax1, x, y, z, color=c, alpha=0.9)
        if not ok:
            n_unreachable += 1

    ax1.set_xlabel('X (mm)'); ax1.set_ylabel('Y (mm)'); ax1.set_zlabel('Z (mm)')
    ax1.set_title('Robot delta - poses le long de la trajectoire')
    ax1.legend(loc='upper left', fontsize=8)

    # --- Angles moteur le long de la trajectoire ---
    ax2 = fig.add_subplot(122)
    all_thetas = []
    reachable_mask = []
    for p in path:
        th = inverse_kinematics(*p)
        reachable_mask.append(not any(t is None for t in th))
        all_thetas.append([np.rad2deg(t) if t is not None else np.nan for t in th])
    all_thetas = np.array(all_thetas)

    for i in range(3):
        ax2.plot(all_thetas[:, i], label=f'moteur {i+1} (phi={np.rad2deg(PHI[i]):.0f} deg)')
    ax2.axhline(np.rad2deg(THETA_MIN), color='red', linestyle=':', linewidth=1, label='limites')
    ax2.axhline(np.rad2deg(THETA_MAX), color='red', linestyle=':', linewidth=1)
    ax2.set_xlabel('indice le long de la trajectoire')
    ax2.set_ylabel('angle moteur (deg)')
    ax2.set_title('Angles moteur le long de la trajectoire')
    ax2.legend(fontsize=8)
    ax2.grid(alpha=0.3)

    n_bad = (~np.array(reachable_mask)).sum()
    if n_bad > 0:
        fig.suptitle(f"Attention : {n_bad}/{len(path)} points de la trajectoire hors d'atteinte", color='red')

    plt.tight_layout()
    if savepath:
        plt.savefig(savepath, dpi=130, bbox_inches='tight')
        print(f"Figure enregistree : {savepath}")
    return fig


def animate_trajectory(path, savepath="delta_animation.gif", fps=20, elev=20, azim=45):
    """Anime le robot le long de la trajectoire et enregistre un GIF."""
    from matplotlib.animation import FuncAnimation, PillowWriter

    fig = plt.figure(figsize=(7, 7))
    ax = fig.add_subplot(111, projection='3d')

    # bornes fixes pour eviter que la vue ne "saute" d'une frame a l'autre
    margin = 50
    all_x = np.concatenate([path[:, 0], [Rb, -Rb]])
    all_y = np.concatenate([path[:, 1], [Rb, -Rb]])
    all_z = np.concatenate([path[:, 2], [0]])
    xlim = (all_x.min() - margin, all_x.max() + margin)
    ylim = (all_y.min() - margin, all_y.max() + margin)
    zlim = (all_z.min() - margin, all_z.max() + margin)

    def update(frame):
        ax.cla()
        ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_zlim(*zlim)
        ax.view_init(elev=elev, azim=azim)
        ax.set_xlabel('X (mm)'); ax.set_ylabel('Y (mm)'); ax.set_zlabel('Z (mm)')

        ax.plot(path[:frame + 1, 0], path[:frame + 1, 1], path[:frame + 1, 2],
                color='black', linewidth=1)
        x, y, z = path[frame]
        ok = plot_robot_pose(ax, x, y, z, color='tab:blue', alpha=0.9)
        suffix = "" if ok else "  (hors d'atteinte)"
        ax.set_title(f"t = {frame}/{len(path) - 1}{suffix}")
        return []

    anim = FuncAnimation(fig, update, frames=len(path), blit=False)
    anim.save(savepath, writer=PillowWriter(fps=fps))
    print(f"Animation enregistree : {savepath}")
    plt.close(fig)
    return anim


# ============================================================
# EXEMPLE D'UTILISATION
# ============================================================
if __name__ == "__main__":
    # Verification rapide IK <-> FK (coherence numerique)
    test_point = (20.0, -15.0, -450.0)
    th = inverse_kinematics(*test_point)
    recon = forward_kinematics(th, guess=test_point)
    print("Test IK->FK :", test_point, "->", th, "-> reconstruit :", recon)

    # Trajectoire circulaire d'exemple
    path = trajectory_circle(radius=60.0, z=-450.0, n_points=80)
    visualize_trajectory(path, savepath="delta_trajectoire_circulaire.png")
    animate_trajectory(path, savepath="delta_animation_circulaire.gif", fps=20)

    # Exemple avec des points personnalises (pick and place)
    waypoints = [(-60, -60, -420), (-60, -60, -480), (60, 60, -480), (60, 60, -420)]
    path2 = trajectory_waypoints(waypoints, n_per_segment=25)
    visualize_trajectory(path2, savepath="delta_trajectoire_points.png")
    animate_trajectory(path2, savepath="delta_animation_points.gif", fps=20)

    plt.show()

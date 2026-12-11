import matplotlib.pyplot as plt
import mujoco
import numpy as np
import imageio

from ccref.discretize import zoh
from ccref.lqr import dlqr
from ccref.models import LinearSystem
from linearize import linearize_analytic, R

TS = 0.002
TH0 = 0.05
T_END = 4.0
T_PUSH = 2.0          # inizio spinta [s]
DT_PUSH = 0.05        # durata [s]
F_PUSH = 100.0        # [N] → impulso 5 N·s


def design_lqr() -> np.ndarray:
    # A, B continui → LinearSystem (C = I 4x4, D = zeri 4x1) → zoh con TS → dlqr
    # Q = diag(1, 1, 100, 1), R = [[0.1]]
    # stampa K e il modulo massimo degli autovalori di Ad - Bd K
    A, B = linearize_analytic()
    C = np.eye(4)
    D = np.zeros((4,1))
    sys_c = LinearSystem(A, B, C, D)
    sys_d = zoh(sys_c, TS)
    Ad=sys_d.A
    Bd=sys_d.B
    Q = np.diag([1, 1, 100, 1])
    R_lqr = np.array([[0.1]])
    P, K = dlqr(Ad, Bd, Q, R_lqr)
    print('K=', K)
    print('max eig=', np.max(np.abs(np.linalg.eigvals(Ad - Bd @ K))))
    return K

def main() -> None:
    K = design_lqr()
    m = mujoco.MjModel.from_xml_path("models/wip_planar.xml")
    d = mujoco.MjData(m)
    id_chassis = m.body("chassis").id

    # stato iniziale come nella prova di caduta, con TH0
    d.qpos=np.array([0, 0, TH0, -TH0])
    d.qvel=0.0
    mujoco.mj_forward(m, d)

    t_log, phi_log, th_log, tau_log, e_log = [], [], [], [], []
    renderer = mujoco.Renderer(m, 480, 640)
    frames = []
    FPS = 30
    while d.time < T_END:
        # stato dai "sensori": phi = psi + theta, phi_dot = psi_dot + theta_dot
        psi = d.qpos[3]
        theta = d.qpos[2]
        psi_dot = d.qvel[3]
        theta_dot = d.qvel[2]
        phi = psi + theta
        phi_dot = psi_dot + theta_dot
        x = np.array([phi, phi_dot, theta, theta_dot])
        tau = float((-K @ x)[0])                     # u = -K x, scalare
        d.ctrl[0] = tau
        # spinta: F_PUSH in x mondo sul chassis se T_PUSH <= t < T_PUSH + DT_PUSH, altrimenti 0
        if T_PUSH <= d.time < T_PUSH + DT_PUSH:
            d.xfrc_applied[id_chassis, 0] = F_PUSH
        else:
            d.xfrc_applied[id_chassis, 0] = 0.0
        mujoco.mj_step(m, d)
        # log: t, phi, theta, tau, e = x - R*(psi + theta)
        t_log.append(d.time)
        phi_log.append(d.qpos[3]+d.qpos[2])
        th_log.append(d.qpos[2])
        tau_log.append(tau)
        e_log.append(d.qpos[0]-R*(d.qpos[3] + d.qpos[2]))
        if len(frames) < d.time * FPS:
            renderer.update_scene(d, camera="side")
            frames.append(renderer.render())

    imageio.mimsave("media/lqr_impulse.mp4", frames, fps=FPS)

    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(8, 8))
    ax[0].plot(t_log, th_log); ax[0].set_ylabel("theta [rad]")
    ax[1].plot(t_log, phi_log); ax[1].set_ylabel("phi [rad]")
    ax[2].plot(t_log, tau_log); ax[2].set_ylabel("tau [N m]")
    ax[3].plot(t_log, e_log); ax[3].set_ylabel("slip e [m]")
    ax[3].set_xlabel("t [s]")
    fig.tight_layout()
    fig.savefig("media/lqr_impulse.png", dpi=150)
    print("max |tau| =", np.max(np.abs(tau_log)))
    print("max |e| =", np.max(np.abs(e_log)))


if __name__ == "__main__":
    main()

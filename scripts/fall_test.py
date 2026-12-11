import mujoco
import numpy as np

R = 0.075            # raggio ruota
LAM = 11.764         # λ = sqrt(∂θ̈/∂θ), modello corretto (lo ricavi nel blocco 3)
TH0 = 0.02           # θ₀ [rad]
T_END = 0.3          # [s]


def main() -> None:
    m = mujoco.MjModel.from_xml_path("models/wip_planar.xml")
    d = mujoco.MjData(m)

    # stato iniziale: qpos = (x, z, theta, psi) = (0, 0, TH0, -TH0), qvel = 0
    d.qpos=np.array([0.0, 0.0, TH0, -TH0])
    d.qvel = 0.0
    mujoco.mj_forward(m, d)

    t_log = []
    th_log = []
    e_log = []
    while d.time < T_END:
        d.ctrl[0] = 0.0
        mujoco.mj_step(m, d)
        # salva d.time, theta e lo scorrimento e = x - R*(psi + theta)
        x = d.qpos[0]
        theta = d.qpos[2]
        psi = d.qpos[3]
        t_log.append(d.time)
        th_log.append(theta)
        e = x - R*(psi + theta)
        e_log.append(e)

    t = np.array(t_log)
    th = np.array(th_log)
    e = np.array(e_log)

    # indice del primo campione con t >= 0.2
    k = np.argmax(t >= 0.2)
    th_lin = TH0 * np.cosh(LAM * t[k])
    print("theta(0.2) mujoco =", th[k], " lineare =", th_lin)
    print("errore relativo =", (th[k] - th_lin)/th_lin)
    print("max |e| =", np.max(np.abs(e)))


if __name__ == "__main__":
    main()

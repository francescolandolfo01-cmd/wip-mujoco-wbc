import numpy as np
import pinocchio as pin
import mujoco

IDX_RED = [0, 2, 3]   # x, theta, psi in qpos/qvel di MuJoCo (z escluso)
R = 0.075
L = 0.264
M_B = 88.1
I_B = 1.364116
M_W = 2.42
I_W = 1.046e-2
G = 9.81

T = np.array([[R, 0.0],
              [0.0, 1.0],
              [1.0, -1.0]])   # (x, theta, psi) = T @ (phi, theta)


def M_h_pin(model, data, q, v):
    # M con pin.crba, h con pin.rnea e accelerazione nulla (np.zeros(model.nv))
    # return M, h
    M=pin.crba(model, data, q)
    h=pin.rnea(model, data, q, v, np.zeros(model.nv))
    return M, h

def M_h_mj(m, d, q, v):
    # scrivi q e v in d.qpos[:] e d.qvel[:], poi mj_forward
    idx = [0, 2, 3]   # posizioni di x, theta, psi in qpos/qvel di MuJoCo
    d.qpos[:] = 0.0
    d.qpos[IDX_RED] = q
    d.qvel[:] = 0.0
    d.qvel[IDX_RED] = v
    mujoco.mj_forward(m, d)
    # M: matrice di zeri nv x nv riempita con mujoco.mj_fullM(m, d, M)
    M=np.zeros((m.nv, m.nv))
    mujoco.mj_fullM(m, d, M)
    M = M[np.ix_(IDX_RED, IDX_RED)]
    # h: d.qfrc_bias.copy()
    h = d.qfrc_bias.copy()
    h = h[np.ix_(IDX_RED)]
    # return M, h
    return M, h


def reduce(M, h):
    # M_r = T^T M T,  h_r = T^T h   (in NumPy: T.T @ M @ T)
    # return M_r, h_r
    M_r = T.T @ M @ T
    h_r = T.T @ h
    return M_r, h_r


def M_h_hand(q_r, v_r):
    # q_r = (phi, theta), v_r = (phi_dot, theta_dot)
    # le tue formule di Lagrange, con np.cos / np.sin
    # M_r: np.array 2x2, h_r: np.array di forma (2,)
    # return M_r, h_r
    phi, th = q_r
    dphi, dth = v_r
    m11 = (M_W+M_B)*R**2+I_W
    m12 = M_B*R*L*np.cos(th)
    m22 = M_B*L**2+I_B
    M_r = np.array([[m11, m12],
                    [m12, m22]])
    c = np.array([-M_B*R*L*np.sin(th)*dth**2, 0.0])
    g = np.array([0.0, -M_B*G*L*np.sin(th)])
    return M_r, c + g

def main():
    model = pin.buildModelFromUrdf("models/wip_planar.urdf")
    data = model.createData()
    m = mujoco.MjModel.from_xml_path("models/wip_planar.xml")
    d = mujoco.MjData(m)
    q_r = np.array([0.4, 0.3])
    v_r = np.array([1.0, -0.5])
    q = T @ q_r
    v = T @ v_r

    # 1. M e h da Pinocchio e da MuJoCo, stampa np.max(np.abs(differenza))
    # 2. riduci quelli di Pinocchio e confrontali con M_h_hand
    # 3. S: d.ctrl[0] = 1.0, mj_forward, stampa d.qfrc_actuator e T.T @ d.qfrc_actuator
    # 1. Pinocchio vs MuJoCo, coordinate piene (x, theta, psi)
    M_pin, h_pin = M_h_pin(model, data, q, v)
    M_mj, h_mj = M_h_mj(m, d, q, v)
    print("shape:", M_pin.shape, M_mj.shape, h_pin.shape, h_mj.shape)
    print("err M pin-mj =", np.max(np.abs(M_pin - M_mj)))
    print("err h pin-mj =", np.max(np.abs(h_pin - h_mj)))

    # 2. ridotte (phi, theta) vs formule a mano
    M_r, h_r = reduce(M_pin, h_pin)
    M_hd, h_hd = M_h_hand(q_r, v_r)               # M_h_hand(...)
    print("M_r =", M_r)
    print("h_r =", h_r)
    print("err M_r =", np.max(np.abs(M_r - M_hd)))
    print("err h_r =", np.max(np.abs(h_r - h_hd)))

    # 3. matrice S dall'attuatore
    d.ctrl[0] = 1.0
    mujoco.mj_forward(m, d)
    print("qfrc_actuator =", d.qfrc_actuator)
    print("S =", T.T @ d.qfrc_actuator[IDX_RED])


if __name__ == "__main__":
    main()

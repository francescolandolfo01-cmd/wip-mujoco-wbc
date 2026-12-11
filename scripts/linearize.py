import numpy as np
import pinocchio as pin

from compare import T, M_h_pin, reduce

R = 0.075
M_W = 2.42
M_B = 88.1
L = 0.264
I_W = 1.046e-2
I_B = 1.364116      # al CoM
G = 9.81
S = np.array([1.0, -1.0])


def f_reduced(model, data, x: np.ndarray, u: float) -> np.ndarray:
    # x = (phi, phi_dot, theta, theta_dot)
    q_r = np.array([x[0], x[2]])
    v_r = np.array([x[1], x[3]])
    # q = T @ (phi, theta), v = T @ (phi_dot, theta_dot)
    q = T @ q_r
    v = T @ v_r
    # M, h da Pinocchio → riduzione → q_dd = solve(M_r, S*u - h_r)
    M, h = M_h_pin(model, data, q, v)
    M_r, h_r = reduce(M, h)
    q_dd = np.linalg.solve(M_r, S*u - h_r)
    # return (phi_dot, phi_dd, theta_dot, theta_dd)
    return np.array([x[1], q_dd[0], x[3], q_dd[1]])


def linearize_analytic() -> tuple[np.ndarray, np.ndarray]:
    # a, b, c, D come nel piano; A (4x4), B (4x1)
    a = (M_W+M_B)*R**2+I_W
    b = M_B*R*L
    c = M_B*L**2+I_B
    D = a*c-b**2

    A = np.array([[0, 1, 0, 0], [0, 0, -b*M_B*G*L/D, 0], [0,0,0,1], [0, 0, a*M_B*G*L/D, 0]])
    B = np.array([[0], [(c+b)/D], [0], [-(a+b)/D]])
    return A, B

def linearize_fd(model, data, eps: float = 1e-6) -> tuple[np.ndarray, np.ndarray]:
    # differenze centrali attorno a x = 0, u = 0
    # colonna j di A: (f(x0 + eps*e_j, 0) - f(x0 - eps*e_j, 0)) / (2*eps)
    # B: lo stesso perturbando u
    x0 = np.zeros(4)      # punto di equilibrio: phi = theta = 0, velocità nulle
    u0 = 0.0
    A = np.zeros((4, 4))
    B = np.zeros((4, 1))

    for j in range(4):    # j = 0, 1, 2, 3  (MATLAB: for j = 1:4)
        dx = np.zeros(4)
        dx[j] = eps
        f_plus = f_reduced(model, data, x0 + dx, u0)
        f_minus = f_reduced(model, data, x0 - dx, u0)
        A[:, j] = (f_plus - f_minus) / (2 * eps)   # colonna j

    f_plus = f_reduced(model, data, x0, u0+eps)
    f_minus = f_reduced(model, data, x0, u0-eps)
    B[:, 0] = (f_plus - f_minus) / (2 * eps)

    return A,B

def main() -> None:
    model = pin.buildModelFromUrdf("models/wip_planar.urdf")
    data = model.createData()
    A_an, B_an = linearize_analytic()
    A_fd, B_fd = linearize_fd(model, data)
    np.set_printoptions(precision=6, suppress=True)
    print("A_an =\n", A_an)
    print("B_an =", B_an.ravel())
    print("err A =", np.max(np.abs(A_an - A_fd)))
    print("err B =", np.max(np.abs(B_an - B_fd)))
    print("lambda =", np.sqrt(A_an[3, 2]))


if __name__ == "__main__":
    main()

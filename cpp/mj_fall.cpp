#include <cmath>
#include <iostream>

#include "mj_sim.h"

constexpr double kTh0{ 0.02 };       // theta0 [rad]
constexpr double kLambda{ 11.764 };  // polo instabile [1/s]
constexpr int kSteps{ 100 };         // 100 x 2 ms = 0.2 s

int main()
{
    // 1. stampa mj_versionString()
    std::cout << mj_versionString() << '\n';
    // 2. MjSim sim{ MODEL_PATH }; se non ok: error() su std::cerr, return 1
    MjSim sim{ MODEL_PATH };
    if(!sim.ok()) {
        std::cerr << sim.error() << '\n';
        return 1;
    }
    // 3. qpos = (x, z, theta, psi) = (0, 0, kTh0, -kTh0), poi forward()
    sim.setQpos(2, kTh0);
    sim.setQpos(3, -kTh0);
    sim.forward();
    // 4. kSteps passi con ctrl 0
    for (int i{ 0 }; i < kSteps; ++i)
    {
        sim.setCtrl(0, 0.0);  // tau = 0 sull'unico attuatore (indice 0)
        sim.step();           // avanza di 2 ms con il ctrl appena scritto
    }


    // 5. stampa t, theta MuJoCo, theta lineare = kTh0 * cosh(kLambda * t), errore relativo in %
    double t{ sim.time() };
    double th_mj{ sim.qpos(2) };
    double th_lin{ kTh0 * std::cosh(kLambda * t) };
    double rel_err { 100.0*std::abs(th_mj - th_lin) / th_lin };
    std::cout << t << ' ' << th_mj << ' ' << th_lin << ' ' << rel_err << '\n';
    // 6. return 0 se l'errore e' < 1 %, altrimenti 1
    if (rel_err < 1)
        return 0;
    else
        return 1;
}

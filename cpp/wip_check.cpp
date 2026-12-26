#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <Eigen/Dense>
#include <cmath>
#include <iostream>
#include <string>

constexpr double kR{ 0.075 };
// kL, kMb, kIb (al CoM), kMw, kIw, kG: stessi valori di compare.py
constexpr double kL{ 0.264 };
constexpr double kMb{ 88.1 };
constexpr double kIb{ 1.364116 };
constexpr double kMw{ 2.42 };
constexpr double kIw{ 1.046e-2 };
constexpr double kG{ 9.81 };

struct ReducedDyn
{
    Eigen::Matrix2d M;
    Eigen::Vector2d h;
};

// Lagrange del WIP ridotto, qr = (phi, theta), vr = (phi_dot, theta_dot)
ReducedDyn wipHand(const Eigen::Vector2d& qr, const Eigen::Vector2d& vr)
{
    ReducedDyn out{};
    // theta = qr(1), theta_dot = vr(1)
    double theta{qr[1]};
    double theta_dot{vr[1]};
    // out.M(0, 0) = ...   out.M(0, 1) = ...   out.M(1, 0) = ...   out.M(1, 1) = ...
    out.M(0, 0)=(kMb + kMw)*kR*kR + kIw;
    out.M(0, 1) = kMb*kR*kL*std::cos(theta);
    out.M(1, 0) = kMb*kR*kL*std::cos(theta);
    out.M(1, 1) = kIb + kMb*kL*kL;
    // out.h(0) = ...      out.h(1) = ...
    out.h(0) = -kMb*kR*kL*std::sin(theta)*theta_dot*theta_dot;
    out.h(1) = -kMb*kG*kL*std::sin(theta);
    return out;
}

int main()
{
    const std::string urdf{ "models/wip_planar.urdf" };

    pinocchio::Model model;
    pinocchio::urdf::buildModel(urdf, model);
    pinocchio::Data data(model);

    // stampa "nq = ..., nv = ..." con model.nq e model.nv
    std::cout << "nq = " << model.nq << "," << "nv = " << model.nv << '\n';

    Eigen::Matrix<double, 3, 2> T;
    T << kR, 0.0,
         0.0, 1.0,
         1.0, -1.0;

    Eigen::Vector2d qr{ 0.4, 0.3 };
    Eigen::Vector2d vr{ 1.0, -0.5 };
    // q = T * qr, v = T * vr, entrambi Eigen::VectorXd
    Eigen::VectorXd q{T * qr};
    Eigen::VectorXd v{T * vr};
    // zero = vettore di zeri lungo model.nv
    Eigen::VectorXd zero{ Eigen::VectorXd::Zero(model.nv) };
    // M: chiama crba (model, data, q), poi copia data.M in un Eigen::MatrixXd M
    // e simmetrizzalo:
    Eigen::MatrixXd M{ pinocchio::crba(model, data, q) };
    // M.triangularView<Eigen::StrictlyLower>() = M.transpose().triangularView<Eigen::StrictlyLower>();
    M.triangularView<Eigen::StrictlyLower>() = M.transpose().triangularView<Eigen::StrictlyLower>();
    // h = rnea con v e accelerazione nulla, copiato in un Eigen::VectorXd
    Eigen::VectorXd h{  pinocchio::rnea(model, data, q, v, zero) };
    // g = rnea con velocità e accelerazione nulle, copiato in un Eigen::VectorXd
    Eigen::VectorXd g{  pinocchio::rnea(model, data, q, zero, zero) };
    // Mr = T^T M T  (Eigen::Matrix2d),  hr = T^T h  (Eigen::Vector2d)
    Eigen::Vector2d hr{ T.transpose()*h };
    Eigen::Matrix2d Mr{ T.transpose()*M*T };
    // stampa M, h, g, Mr, hr, ognuno con il nome davanti e std::endl
    std::cout << "M = " << M << std::endl;
    std::cout << "h = " << h << std::endl;
    std::cout << "g = " << g << std::endl;
    std::cout << "Mr = " << Mr << std::endl;
    std::cout << "hr = " << hr << std::endl;

    // hand = wipHand(qr, vr)
    ReducedDyn hand = wipHand(qr, vr);
    // errM = (Mr - hand.M).cwiseAbs().maxCoeff();  stesso per errh con hr e hand.h
    double errM = (Mr - hand.M).cwiseAbs().maxCoeff();
    double errh = (hr - hand.h).cwiseAbs().maxCoeff();
    // stampa errM ed errh
    std::cout << "errM = " << errM << std::endl;
    std::cout << "errh = " << errh << std::endl;
    // se entrambi < 1e-10: stampa "OK" e return 0, altrimenti stampa "FAIL" e return 1
    if(errM< 1e-10 && errh< 1e-10) {
        std::cout << "OK" << '\n';
        return 0;
    }
    else
        std::cout << "FAIL" << '\n';
        return 1;
}

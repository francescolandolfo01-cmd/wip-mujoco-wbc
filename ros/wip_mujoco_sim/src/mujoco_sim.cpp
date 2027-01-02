#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
// include di JointState (ripasso 0b)
#include "mj_sim.h"
#include "sensor_msgs/msg/joint_state.hpp"

class MujocoSim : public rclcpp::Node
{
public:
    MujocoSim() : Node("mujoco_sim")
    {
        // 1. se il modello non e' caricato: RCLCPP_ERROR con m_sim.error().c_str(), return
        if(!m_sim.ok()) {
            RCLCPP_ERROR(get_logger(), "%s", m_sim.error().c_str());
            return;
        }
        // 2. parametro double "theta0" (default 0.02); qpos = (0, 0, theta0, -theta0); forward()
        declare_parameter("theta0", 0.02);
        double theta0{ get_parameter("theta0").as_double() };
        m_sim.setQpos(2, theta0);
        m_sim.setQpos(3, -theta0);
        m_sim.forward();
        // 3. publisher JointState su "joint_states" con SensorDataQoS
        m_statePub = create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::SensorDataQoS());
        // 4. timer 2 ms -> onTimer
        m_timer = create_wall_timer(std::chrono::milliseconds(2), [this]() {onTimer();});
    }

private:
    void onTimer()
    {
        // 1. ctrl 0 e un passo di simulazione
        m_sim.setCtrl(0, 0.0);
        m_sim.step();
        // 2. JointState: header.stamp = now(); name = {"x", "z", "theta", "psi"};
        //    position e velocity (4 elementi ciascuno) da qpos/qvel
        // 2. JointState con lo stato appena calcolato
        auto msg = sensor_msgs::msg::JointState();
        msg.header.stamp = now();
        msg.name = { "x", "z", "theta", "psi" };
        msg.position = { m_sim.qpos(0), m_sim.qpos(1), m_sim.qpos(2), m_sim.qpos(3) };
        msg.velocity = { m_sim.qvel(0), m_sim.qvel(1), m_sim.qvel(2), m_sim.qvel(3) };

        // 3. publish
        m_statePub->publish(msg);
    }

    MjSim m_sim{ MODEL_PATH };
    // membri publisher e timer
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr m_statePub{};
    rclcpp::TimerBase::SharedPtr m_timer{};
};

// main come in plant_sim.cpp
int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MujocoSim>());
    rclcpp::shutdown();
    return 0;
}

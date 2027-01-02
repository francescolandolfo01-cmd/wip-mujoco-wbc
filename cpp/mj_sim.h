#pragma once

#include <string>
#include <mujoco/mujoco.h>

// Possiede mjModel e mjData: li crea nel costruttore, li libera nel distruttore.
class MjSim
{
public:
    MjSim(const std::string& xmlPath)
    {
        std::string err(1000, '\0');  // buffer per il messaggio di errore di MuJoCo
        // 1. m_model = mj_loadXML(percorso, nessun VFS, buffer, capacita' del buffer)
        //    percorso: xmlPath.c_str()   buffer: err.data()   capacita': err.size()
        m_model = mj_loadXML(xmlPath.c_str(), nullptr, err.data(), err.size());
        // 2. se m_model e' nullo: m_error = err.c_str(); return;
        if(m_model == nullptr) {
            m_error = err.c_str();
            return;
        }
        // 3. m_data = mj_makeData(...)
        m_data = mj_makeData(m_model);
    }

    ~MjSim()
    {
        // libera nell'ordine giusto, solo i puntatori non nulli
        if (m_data != nullptr)
            mj_deleteData(m_data);
        if (m_model != nullptr)
            mj_deleteModel(m_model);
    }

    MjSim(const MjSim&) = delete;

    // da scrivere: ok() const (true se m_data non e' nullo), error() const,
    bool ok() const {
        if (m_data != nullptr)
            return true;

        return false;
    }
    std::string error() const { return m_error; }
    // time() const, qpos(int i) const, qvel(int i) const,
    double time() const { return m_data->time; }
    double qpos(int i) const { return m_data->qpos[i]; }
    double qvel(int i) const { return m_data->qvel[i]; }
    // setQpos(int i, double v), setCtrl(int i, double v),
    void setQpos(int i, double v) { m_data->qpos[i] = v; }
    void setCtrl(int i, double v) { m_data->ctrl[i] = v; }
    // forward() -> mj_forward, step() -> mj_step
    void forward() { mj_forward(m_model, m_data); }
    void step() { mj_step(m_model, m_data); }
private:
    mjModel* m_model{ nullptr };
    mjData* m_data{ nullptr };
    std::string m_error{};
};

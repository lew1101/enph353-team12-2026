#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/wrench.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace vehicle_gazebo
{
/// Holds the latest requested body-frame wrench and applies it at the link
/// COM. This is an actuator interface, not a flight controller or a dynamics
/// model.
class WrenchAdapter final : public gz::sim::System,
                            public gz::sim::ISystemConfigure,
                            public gz::sim::ISystemPreUpdate,
                            public gz::sim::ISystemReset
{
  public:
    void Configure(const gz::sim::Entity &_entity, const std::shared_ptr<const sdf::Element> &_sdf,
                   gz::sim::EntityComponentManager &_ecm, gz::sim::EventManager &) override
    {
        gz::sim::Model model(_entity);

        if (!model.Valid(_ecm)) {
            gzerr << "WrenchAdapter must be attached to a model.\n";
            return;
        }
        const auto linkName = _sdf->Get<std::string>("link_name", "base_link").first;

        this->link = gz::sim::Link(model.LinkByName(_ecm, linkName));

        if (!this->link.Valid(_ecm) ||
            !_ecm.Component<gz::sim::components::Inertial>(this->link.Entity())) {
            gzerr << "WrenchAdapter: missing link or inertia for [" << linkName << "].\n";
            return;
        }

        const double timeout = _sdf->Get<double>("command_timeout", 0.0).first;
        if (!std::isfinite(timeout) || timeout < 0.0) {
            gzerr << "WrenchAdapter: command_timeout must be finite and nonnegative.\n";
            return;
        }

        this->timeout = std::chrono::duration<double>(timeout);
        const auto topic = _sdf->Get<std::string>("topic", "/vehicle/wrench_cmd").first;

        this->enabled = this->node.Subscribe(topic, &WrenchAdapter::OnCommand, this);

        if (!this->enabled) {
            gzerr << "WrenchAdapter: could not subscribe to [" << topic << "].\n";
            return;
        }

        gzmsg << "WrenchAdapter: [" << model.Name(_ecm) << "::" << linkName << "] listens on ["
              << topic << "] (body-frame N / N m, applied at COM, " << "timeout " << timeout
              << " s; zero disables timeout).\n";
    }

    void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
    {
        if (!this->enabled) {
            return;
        }

        if (_info.simTime < this->lastStepTime) {
            this->ClearCommand();
        }

        this->lastStepTime = _info.simTime;

        if (_info.paused) {
            return;
        }

        Command command;

        {
            std::lock_guard<std::mutex> lock(this->mutex);
            if (this->revision != this->appliedRevision) {
                this->lastCommandTime = _info.simTime;
                this->appliedRevision = this->revision;
            }
            command = this->command;
        }

        if (this->timeout.count() > 0.0 && _info.simTime - this->lastCommandTime > this->timeout) {
            command = {};
        }

        const auto *inertial = _ecm.Component<gz::sim::components::Inertial>(this->link.Entity());

        if (!this->link.Valid(_ecm) || !inertial) {
            return;
        }

        const auto worldPose = this->link.WorldPose(_ecm);

        if (!worldPose) {
            return;
        }

        // Rotate the held body-frame command each step as the link turns.
        const auto &rotation = worldPose->Rot();

        // The URDF's fixed-joint reduction shifts the combined COM. Reading it from
        // Gazebo avoids hard-coding a mesh- or mass-dependent application point.
        this->link.AddWorldWrench(_ecm, rotation.RotateVector(command.force),
                                  rotation.RotateVector(command.torque),
                                  inertial->Data().Pose().Pos());
    }

    void Reset(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &) override
    {
        this->ClearCommand();
        this->lastStepTime = _info.simTime;
        this->lastCommandTime = _info.simTime;
    }

  private:
    struct Command {
        gz::math::Vector3d force{0, 0, 0};
        gz::math::Vector3d torque{0, 0, 0};
    };

    void OnCommand(const gz::msgs::Wrench &_msg)
    {
        Command next;

        next.force.Set(_msg.force().x(), _msg.force().y(), _msg.force().z());
        next.torque.Set(_msg.torque().x(), _msg.torque().y(), _msg.torque().z());

        for (unsigned int axis = 0; axis < 3; ++axis) {
            if (!std::isfinite(next.force[axis]) || !std::isfinite(next.torque[axis])) {
                gzwarn << "WrenchAdapter: ignoring a nonfinite force/torque command.\n";
                return;
            }
        }
        std::lock_guard<std::mutex> lock(this->mutex);

        this->command = next;
        ++this->revision;
    }

    void ClearCommand()
    {
        std::lock_guard<std::mutex> lock(this->mutex);

        this->command = {};
        ++this->revision;
    }

  private:
    std::mutex mutex;
    Command command;
    bool enabled{false};

    gz::sim::Link link;
    // Destroy the transport subscriber before the state its callback accesses.
    gz::transport::Node node;

    std::uint64_t revision{0};
    std::uint64_t appliedRevision{0};

    std::chrono::duration<double> timeout{0};
    std::chrono::steady_clock::duration lastCommandTime{0};
    std::chrono::steady_clock::duration lastStepTime{0};
};
} // namespace vehicle_gazebo

GZ_ADD_PLUGIN(vehicle_gazebo::WrenchAdapter, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
GZ_ADD_PLUGIN_ALIAS(vehicle_gazebo::WrenchAdapter, "vehicle_gazebo::WrenchAdapter")

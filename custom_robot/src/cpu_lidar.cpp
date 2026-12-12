#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/laserscan.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/CustomSensor.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/RaycastData.hh>
#include <gz/transport/Node.hh>
#if __has_include(<gz/sim/components/NeedsRaycast.hh>)
#include <gz/sim/components/NeedsRaycast.hh>
#include <gz/sim/components/WorldPose.hh>
#define CUSTOM_ROBOT_NEEDS_RAYCAST
#endif

namespace custom_robot
{
namespace sim = gz::sim;
namespace components = gz::sim::components;
using Duration = std::chrono::steady_clock::duration;

class CpuLidar : public sim::System,
                 public sim::ISystemConfigure,
                 public sim::ISystemPreUpdate,
                 public sim::ISystemPostUpdate
{
  public: void Configure(const sim::Entity &entity,
      const std::shared_ptr<const sdf::Element> &,
      sim::EntityComponentManager &ecm, sim::EventManager &) override
  {
    const sim::Model model(entity);
    const auto link = model.LinkByName(ecm, "base_scan");
    sensor = ecm.EntityByComponents(components::ParentEntity(link),
        components::Name("hls_lfcd_lds"));
    const auto *custom = ecm.Component<components::CustomSensor>(sensor);
    if (!custom)
    {
      gzerr << "CpuLidar requires hls_lfcd_lds on base_scan\n";
      sensor = sim::kNullEntity;
      return;
    }

    const auto &description = custom->Data();
    const auto spec = description.Element()->GetElement("gz:lidar");
    const auto horizontal = spec->GetElement("scan")->GetElement("horizontal");
    const auto range = spec->GetElement("range");
    const auto noise = spec->GetElement("noise");
    const auto count = horizontal->Get<unsigned int>("samples");
    minAngle = horizontal->Get<double>("min_angle");
    maxAngle = horizontal->Get<double>("max_angle");
    minRange = range->Get<double>("min");
    maxRange = range->Get<double>("max");
    noiseStdDev = noise->Get<double>("stddev");
    if (count < 2 || !std::isfinite(minAngle) || !std::isfinite(maxAngle) ||
        maxAngle <= minAngle || !std::isfinite(minRange) || minRange < rayStart || maxRange <= minRange ||
        !std::isfinite(maxRange) || !(noiseStdDev >= 0.0) ||
        !std::isfinite(noiseStdDev) || !std::isfinite(description.UpdateRate()) ||
        !(description.UpdateRate() > 0.0))
    {
      gzerr << "Invalid CpuLidar scan configuration\n";
      sensor = sim::kNullEntity;
      return;
    }
    angleStep = (maxAngle - minAngle) / (count - 1);
    period = std::chrono::duration_cast<Duration>(
        std::chrono::duration<double>(1.0 / description.UpdateRate()));
    const auto prefix = model.Name(ecm);
    frame = description.Element()->Get<std::string>("gz_frame_id", "").first;
    if (frame.empty() || frame == "base_scan")
      frame = prefix + "/base_scan";
    auto topic = description.Topic();
    if (topic.empty() || topic == "scan")
      topic = "/model/" + prefix + "/scan";
    publisher = node.Advertise<gz::msgs::LaserScan>(topic);
    if (!publisher)
      gzerr << "CpuLidar could not advertise " << topic << '\n';

    rays.reserve(count);
    for (unsigned int i = 0; i < count; ++i)
    {
      const auto angle = minAngle + i * angleStep;
      const gz::math::Vector3d direction(std::cos(angle), std::sin(angle), 0);
      rays.push_back({rayStart * direction, maxRange * direction});
    }
#ifdef CUSTOM_ROBOT_NEEDS_RAYCAST
    ecm.CreateComponent(sensor, components::NeedsRaycast(false));
    if (!ecm.Component<components::WorldPose>(sensor))
      ecm.CreateComponent(sensor, components::WorldPose());
#endif
  }

  public: void PreUpdate(const sim::UpdateInfo &info,
      sim::EntityComponentManager &ecm) override
  {
    if (info.paused || sensor == sim::kNullEntity || !publisher)
      return;

    if (info.dt < Duration::zero())
      nextScan = info.simTime;

    requested = info.simTime >= nextScan;
    if (requested)
    {
      nextScan = info.simTime + period;
      ecm.SetComponentData<components::RaycastData>(
          sensor, components::RaycastDataInfo{rays, {}});
#ifdef CUSTOM_ROBOT_NEEDS_RAYCAST
      ecm.SetComponentData<components::NeedsRaycast>(sensor, true);
#endif
    }
    else
    {
      // Harmonic 8.15 casts every ray in the component on each physics step.
      ecm.RemoveComponent<components::RaycastData>(sensor);
    }
  }

  public: void PostUpdate(const sim::UpdateInfo &info,
      const sim::EntityComponentManager &ecm) override
  {
    if (info.paused || !requested)
      return;
    const auto *data = ecm.Component<components::RaycastData>(sensor);
    if (!data || data->Data().results.size() != rays.size())
    {
      if (!reportedUnavailable)
        gzerr << "CpuLidar received no physics results. Use the DART engine "
                 "with the ODE or Bullet collision detector.\n";
      reportedUnavailable = true;
      return;
    }

    gz::msgs::LaserScan scan;
    auto *header = scan.mutable_header();
    const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(info.simTime);
    header->mutable_stamp()->set_sec(seconds.count());
    header->mutable_stamp()->set_nsec(
        std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime - seconds).count());
    auto *frameField = header->add_data();
    frameField->set_key("frame_id");
    frameField->add_value(frame);
    scan.set_frame(frame);
    scan.set_angle_min(minAngle);
    scan.set_angle_max(maxAngle);
    scan.set_angle_step(angleStep);
    scan.set_count(rays.size());
    scan.set_range_min(minRange);
    scan.set_range_max(maxRange);
    scan.set_vertical_count(1);
    for (const auto &hit : data->Data().results)
    {
      const double fraction = hit.fraction;
      double distance = std::numeric_limits<double>::infinity();
      if (std::isfinite(fraction) && fraction >= 0.0 && fraction <= 1.0)
      {
        distance = rayStart + fraction * (maxRange - rayStart);
        if (noiseStdDev > 0.0)
          distance += noiseStdDev * normal(random);
        if (distance < minRange)
          distance = -std::numeric_limits<double>::infinity();
        else if (distance > maxRange)
          distance = std::numeric_limits<double>::infinity();
      }
      scan.add_ranges(distance);
      scan.add_intensities(0.0);
    }
    publisher.Publish(scan);
  }

  // At the scan plane the robot's only collision is the LiDAR housing.
  // Its furthest point is 0.012 + 0.0508 m from the sensor origin.
  private: static constexpr double rayStart = 0.07;
  private: sim::Entity sensor{sim::kNullEntity};
  private: std::vector<components::RayInfo> rays;
  private: Duration period{}, nextScan{};
  private: double minAngle{}, maxAngle{}, angleStep{}, minRange{}, maxRange{}, noiseStdDev{};
  private: std::string frame;
  private: bool requested{false}, reportedUnavailable{false};
  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher publisher;
  private: std::mt19937 random{std::random_device{}()};
  private: std::normal_distribution<double> normal;
};
}

GZ_ADD_PLUGIN(custom_robot::CpuLidar, gz::sim::System,
    gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)

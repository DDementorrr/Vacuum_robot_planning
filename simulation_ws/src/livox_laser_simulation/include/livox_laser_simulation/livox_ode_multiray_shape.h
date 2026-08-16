#ifndef LIVOX_LASER_SIMULATION_ODE_MULTIRAY_SHAPE_H
#define LIVOX_LASER_SIMULATION_ODE_MULTIRAY_SHAPE_H

#include <gazebo/ode/common.h>
#include <gazebo/physics/ode/ODEMultiRayShape.hh>
#include <ignition/math/Vector3.hh>

namespace gazebo {
namespace physics {

class GZ_PHYSICS_VISIBLE LivoxOdeMultiRayShape : public ODEMultiRayShape {
 public:
  explicit LivoxOdeMultiRayShape(CollisionPtr parent);
  ~LivoxOdeMultiRayShape() override;

  void Init() override;

  std::vector<RayShapePtr>& RayShapes() { return rays; }

  // Expose Gazebo's protected ODE ray factory for the rotating scan pattern.
  void AddRay(const ignition::math::Vector3d& start,
              const ignition::math::Vector3d& end);
};

}  // namespace physics
}  // namespace gazebo

#endif  // LIVOX_LASER_SIMULATION_ODE_MULTIRAY_SHAPE_H

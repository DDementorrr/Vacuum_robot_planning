#include "livox_laser_simulation/livox_ode_multiray_shape.h"

namespace gazebo {
namespace physics {

LivoxOdeMultiRayShape::LivoxOdeMultiRayShape(CollisionPtr parent)
    : ODEMultiRayShape(parent) {}

LivoxOdeMultiRayShape::~LivoxOdeMultiRayShape() = default;

void LivoxOdeMultiRayShape::AddRay(const ignition::math::Vector3d& start,
                                   const ignition::math::Vector3d& end) {
  ODEMultiRayShape::AddRay(start, end);
}

void LivoxOdeMultiRayShape::Init() {
  rayElem = sdf->GetElement("ray");
  scanElem = rayElem->GetElement("scan");
  horzElem = scanElem->GetElement("horizontal");
  rangeElem = rayElem->GetElement("range");
  if (scanElem->HasElement("vertical")) {
    vertElem = scanElem->GetElement("vertical");
  }
}

}  // namespace physics
}  // namespace gazebo

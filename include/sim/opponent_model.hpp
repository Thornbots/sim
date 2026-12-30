// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// How opponent_driver redraws an opponent's URDF from its collision shapes.

#ifndef SIM__OPPONENT_MODEL_HPP_
#define SIM__OPPONENT_MODEL_HPP_

#include <tinyxml2.h>

#include <cstring>
#include <functional>

namespace sim
{

inline void visit_elements(tinyxml2::XMLElement * element,
  const std::function<void(tinyxml2::XMLElement *)> & visitor)
{
  visitor(element);
  for (auto * child = element->FirstChildElement(); child; child = child->NextSiblingElement()) {
    visit_elements(child, visitor);
  }
}

// Keep the collision-shape view used by the other E2E stages. The chassis hull
// reaches within 1 cm of the lidar plane; the CAD chassis stays 6 cm under. So it
// is hidden from the lidar (README.md#which-robots-the-lidar-sees).
inline void use_collision_visuals(tinyxml2::XMLDocument & document)
{
  visit_elements(document.RootElement(), [&document](tinyxml2::XMLElement * element) {
    if (std::strcmp(element->Name(), "gazebo") == 0 && element->Attribute("reference", "root")) {
      auto * visual = element->FirstChildElement("visual");
      if (auto * flags = visual ? visual->FirstChildElement("visibility_flags") : nullptr) {
        flags->SetText("0xFFFFFFFE");
      }
      return;
    }
    if (std::strcmp(element->Name(), "link") != 0 || !element->FirstChildElement("collision")) {
      return;
    }
    while (auto * visual = element->FirstChildElement("visual")) {element->DeleteChild(visual);}
    for (auto * collision = element->FirstChildElement("collision"); collision;
      collision = collision->NextSiblingElement("collision"))
    {
      auto * visual = document.NewElement("visual");
      for (auto * child = collision->FirstChildElement(); child;
        child = child->NextSiblingElement())
      {
        visual->InsertEndChild(child->DeepClone(&document));
      }
      const auto * link_name = element->Attribute("name");
      if (link_name && std::strcmp(link_name, "root") == 0) {
        auto * geometry = visual->FirstChildElement("geometry");
        if (auto * mesh = geometry ? geometry->FirstChildElement("mesh") : nullptr) {
          mesh->SetAttribute("scale", "0.75 0.75 1");
        }
      }
      element->InsertEndChild(visual);
    }
  });
}

}  // namespace sim

#endif  // SIM__OPPONENT_MODEL_HPP_

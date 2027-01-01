// Copyright 2026 Thornbots
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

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

}

#endif

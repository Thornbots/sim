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

#ifndef SIM__MCB_AIM_TOPICS_HPP_
#define SIM__MCB_AIM_TOPICS_HPP_

namespace sim::mcb_aim
{
// kFireTopic is a Vector3Stamped: stamp = request, x = request to chamber exit (s),
// y = plan time to chamber exit (s).
constexpr char kAimTopic[] = "/mcb_aim_standin/aim";
constexpr char kFireTopic[] = "/mcb_aim_standin/fire";
}

#endif

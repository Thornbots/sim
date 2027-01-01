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

#pragma once

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace sim::tools {
using Json = nlohmann::ordered_json;
inline std::string read(const std::filesystem::path &path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open " + path.string());
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
inline void write(const std::filesystem::path &path, const std::string &text) {
  std::ofstream output(path);
  if (!output || !(output << text)) throw std::runtime_error("cannot write " + path.string());
}
inline Json parse(const std::string &line) {
  // Python's JSON encoder writes NaN and Infinity; old logs contain them.
  std::string text;
  bool quoted = false, escaped = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (!quoted) {
      bool matched = false;
      for (const std::string token : {"-Infinity", "Infinity", "NaN"}) {
        if (line.compare(i, token.size(), token) == 0) {
          text += '"' + std::string("__python_float_") + token + '"';
          i += token.size() - 1;
          matched = true;
          break;
        }
      }
      if (matched) continue;
    }
    text += c;
    if (c == '"' && !escaped) quoted = !quoted;
    escaped = quoted && c == '\\' && !escaped;
  }
  Json value = Json::parse(text);
  const auto restore = [](auto &&self, Json &item) -> void {
    if (item.is_structured()) {
      for (auto &child : item) self(self, child);
    } else if (item.is_string()) {
      const auto s = item.get<std::string>();
      if (s == "__python_float_NaN") item = std::numeric_limits<double>::quiet_NaN();
      else if (s == "__python_float_Infinity") item = std::numeric_limits<double>::infinity();
      else if (s == "__python_float_-Infinity") item = -std::numeric_limits<double>::infinity();
    }
  };
  restore(restore, value);
  return value;
}
inline std::vector<Json> json_lines(const std::filesystem::path &path) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("cannot open " + path.string());
  std::vector<Json> rows;
  std::string line;
  while (std::getline(input, line)) {
    if (line.find_first_not_of(" \t\r\n") != std::string::npos) rows.push_back(parse(line));
  }
  return rows;
}
inline double percentile(std::vector<double> values, double percent) {
  std::sort(values.begin(), values.end());
  // Ties to even, as Python's round.
  const auto index = static_cast<std::size_t>(std::nearbyint(percent / 100 * (values.size() - 1)));
  return values.at(std::min(values.size() - 1, index));
}
}

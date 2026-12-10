#pragma once

#include <rpp_ros2/script_layout.hpp>

#include <algorithm>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace rpp_ros2
{
// Export the graph from the same management snapshot as the prepared routes.
template<class Graph>
class ScriptGraphWriter
{
public:
  using Port = typename Graph::_ports_type::value_type;
  using Layout = typename Port::_layout_type;
  using Indices = std::vector<std::size_t>;

  explicit ScriptGraphWriter(Graph & graph) : graph_(graph) {}

  static std::string id(const std::string & owner, const std::string & port)
  {return owner + "/" + port;}

  Port & port(const std::string & owner, const std::string & key, const std::string & name,
    std::uint8_t direction, const rpp_interfaces::FieldLayout & fields = {},
    const std::string & topic = {}, const std::string & topic_type = {})
  {
    auto & ports = owner.empty() ? graph_.ports : component(owner).ports;
    auto & entry = ports.emplace_back();
    entry.id = id(owner, key);
    entry.name = name;
    entry.direction = direction;
    entry.layout = describe_numeric_layout<Layout>(fields);
    entry.topic = topic;
    entry.topic_type = topic_type;
    return entry;
  }

  Port & capability_port(
    const std::string & owner, const std::string & key, const std::string & name,
    std::uint8_t direction, const std::string & interface_type,
    const std::string & interface_variant = {})
  {
    auto & entry = port(owner, key, name, direction);
    entry.interface_type = interface_type;
    entry.interface_variant = interface_variant;
    return entry;
  }

  bool has_port(const std::string & id) {return find_port(id) != nullptr;}

  void bind(const std::string & from, const std::string & to, const std::string & scope = {},
    const Indices & direct = {})
  {
    auto & edge = graph_.bindings.emplace_back();
    edge.from_port = from;
    edge.to_port = to;
    edge.scope_component = scope;
    if (direct.empty()) {return;}
    const auto & source = lookup(from).layout;
    const auto & destination = lookup(to).layout;
    for (std::size_t index = 0; index < destination.fields.size(); ++index) {
      const auto & target = destination.fields[index];
      if (target.offset >= direct.size() || target.width > direct.size() - target.offset) {
        continue;
      }
      const auto origin = direct[target.offset];
      const auto field = std::find_if(source.fields.begin(), source.fields.end(),
        [&](const auto & candidate) {
          return candidate.offset == origin && candidate.width == target.width;
        });
      if (field == source.fields.end()) {continue;}
      bool complete = true;
      for (std::size_t scalar = 0; scalar < target.width; ++scalar) {
        complete &= direct[target.offset + scalar] == origin + scalar;
      }
      if (complete) {
        auto & pair = edge.fields.emplace_back();
        pair.from_field = static_cast<std::uint32_t>(field - source.fields.begin());
        pair.to_field = static_cast<std::uint32_t>(index);
      }
    }
  }

  // Joins prepared routes through the same shared scalar buffer.
  void bind_shared(const std::string & from, const Indices & writes,
    const std::string & to, const Indices & reads)
  {
    std::unordered_map<std::size_t, std::size_t> written;
    written.reserve(writes.size());
    for (std::size_t index = 0; index < writes.size(); ++index) {
      written.emplace(writes[index], index);
    }
    Indices direct;
    direct.reserve(reads.size());
    bool connected = false;
    for (const auto cell : reads) {
      const auto write = written.find(cell);
      connected |= write != written.end();
      direct.push_back(write == written.end() ? writes.size() : write->second);
    }
    if (connected) {bind(from, to, {}, direct);}
  }

private:
  typename Graph::_components_type::value_type & component(const std::string & id)
  {
    const auto found = std::find_if(graph_.components.begin(), graph_.components.end(),
      [&](const auto & entry) {return entry.id == id;});
    if (found == graph_.components.end()) {throw std::logic_error("Unknown graph component: " + id);}
    return *found;
  }

  Port * find_port(const std::string & id)
  {
    const auto find = [&](auto & ports) -> Port * {
      const auto found = std::find_if(ports.begin(), ports.end(),
        [&](const auto & entry) {return entry.id == id;});
      return found == ports.end() ? nullptr : &*found;
    };
    if (auto * port = find(graph_.ports)) {return port;}
    for (auto & owner : graph_.components) {
      if (auto * port = find(owner.ports)) {return port;}
    }
    return nullptr;
  }

  Port & lookup(const std::string & id)
  {
    if (auto * port = find_port(id)) {return *port;}
    throw std::logic_error("Unknown graph port: " + id);
  }

  Graph & graph_;
};
}  // namespace rpp_ros2

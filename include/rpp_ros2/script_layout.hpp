#pragma once

#include <rpp_cpp/context.hpp>
#include <rpp_interfaces/field_layout.hpp>

#include <cstddef>
#include <cstdint>
#include <string>

namespace rpp_ros2
{
template<class NumericLayout>
NumericLayout describe_numeric_layout(const rpp_interfaces::FieldLayout & layout)
{
  NumericLayout description;
  description.value_count = static_cast<std::uint32_t>(layout.size());
  for (std::size_t index = 0; index < layout.fields().size(); ++index) {
    const auto & field = layout.fields()[index];
    const auto & range = layout.ranges()[index];
    auto & output = description.fields.emplace_back();
    output.name = field.name;
    output.coordinate_kind = field.kind;
    output.quantity = field.quantity;
    output.offset = static_cast<std::uint32_t>(range.offset);
    output.width = static_cast<std::uint32_t>(range.size);
    output.frame_id = field.frameId;
    output.child_frame_id = field.childFrameId;
    output.resource = field.resource;
  }
  return description;
}

inline std::string layout_component_id(
  const std::string & slot, const std::string & name, const std::string & parent_id = "")
{
  return (parent_id.empty() ? "" : parent_id + "/") + slot + "/" + name;
}

// Walk loaded components on the runtime owner thread. The callback adds domain-specific ports.
template<class ScriptGraph, class AddPorts>
void add_component_tree(
  ScriptGraph & description, const rpp::SubcomponentContext & component,
  const std::string & slot, const AddPorts & add_ports, const std::string & parent_id = "")
{
  const auto id = layout_component_id(slot, component.get_name(), parent_id);
  auto & entry = description.components.emplace_back();
  entry.id = id;
  entry.parent_id = parent_id;
  entry.slot = slot;
  entry.name = component.get_name();
  entry.plugin = component.get_plugin_name();
  add_ports(component, entry);
  for (const auto & [child_slot, child] : component.get_subcomponents()) {
    add_component_tree(description, *child, child_slot, add_ports, id);
  }
}

template<class ScriptGraph, class AddPorts>
void add_script_components(
  ScriptGraph & description, const rpp::ComponentContext & context,
  const AddPorts & add_ports)
{
  for (const auto & slot : context.list_subcomponents()) {
    for (const auto & component : context.enumerate_subcomponent_contexts(slot)) {
      add_component_tree(description, *component, slot, add_ports);
    }
  }
}
}  // namespace rpp_ros2

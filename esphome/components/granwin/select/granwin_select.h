#pragma once

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/select/select.h"
#include "esphome/core/helpers.h"

namespace esphome::granwin {

class GranwinSelect final : public select::Select {
 public:
  // Called from generated code before setup, after the datapoint setters
  void register_listeners();
  // Called from the hub's dump_config()
  void dump_child_config();

  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }
  void set_optimistic(bool optimistic) { this->optimistic_ = optimistic; }
  void set_select_id(uint8_t select_id) { this->select_id_ = select_id; }
  void set_select_mappings(std::initializer_list<uint8_t> mappings) { this->mappings_ = mappings; }

 protected:
  void control(size_t index) override;

  Granwin *parent_;
  bool optimistic_ = false;
  uint8_t select_id_;
  FixedVector<uint8_t> mappings_;
};

}  // namespace esphome::granwin

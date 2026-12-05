#pragma once

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/switch/switch.h"

namespace esphome::granwin {

class GranwinSwitch final : public switch_::Switch {
 public:
  // Called from generated code before setup, after the datapoint setters
  void register_listeners();
  // Called from the hub's dump_config()
  void dump_child_config();
  void set_switch_id(uint8_t switch_id) { this->switch_id_ = switch_id; }

  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }

 protected:
  void write_state(bool state) override;

  Granwin *parent_;
  uint8_t switch_id_{0};
};

}  // namespace esphome::granwin

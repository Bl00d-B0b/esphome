#pragma once

#include "esphome/components/granwin/granwin.h"
#include "esphome/components/number/number.h"

namespace esphome::granwin {

class GranwinNumber final : public number::Number {
 public:
  // Called from generated code before setup, after the datapoint setters
  void register_listeners();
  // Called from the hub's dump_config()
  void dump_child_config();
  void set_number_id(uint8_t number_id) { this->number_id_ = number_id; }
  void set_write_multiply(float factor) { this->multiply_by_ = factor; }
  void set_signed(bool is_signed) { this->signed_ = is_signed; }

  void set_granwin_parent(Granwin *parent) { this->parent_ = parent; }

 protected:
  void control(float value) override;

  Granwin *parent_;
  uint8_t number_id_{0};
  float multiply_by_{1.0};
  bool signed_{false};
};

}  // namespace esphome::granwin

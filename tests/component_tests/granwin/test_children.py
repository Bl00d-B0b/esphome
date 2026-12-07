"""The generated code of the granwin hub and its platforms."""

from collections.abc import Callable
from pathlib import Path


def test_children_register_after_hub_listeners(
    generate_main: Callable[[str | Path], str],
    component_config_path: Callable[[str], Path],
) -> None:
    main_cpp = generate_main(component_config_path("children.yaml"))

    for child in (
        "sensor",
        "binary_sensor",
        "switch",
        "number",
        "select",
        "text_sensor",
    ):
        assert f"granwin_{child}->set_granwin_parent(granwin_hub);" in main_cpp
        assert f"granwin_{child}->register_listeners();" in main_cpp

    # The hub's own listeners come before those of the entities
    assert main_cpp.index("granwin_hub->register_listener(1,") < main_cpp.index(
        "granwin_sensor->register_listeners();"
    )
    # A typed automation gets the field of its type
    assert "x.value_string" in main_cpp
    assert "granwin_hub->set_mcu_watchdog(240000);" in main_cpp
    assert "granwin_hub->add_ignore_mcu_update_on_datapoints(30);" in main_cpp
    assert "granwin_hub->set_time_id(sntp_time);" in main_cpp
    assert "granwin_hub->set_dump_publisher(" in main_cpp
    assert "granwin_binary_sensor->set_bitmask(" in main_cpp

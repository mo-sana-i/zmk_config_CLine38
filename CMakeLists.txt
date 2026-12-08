# CLine38 in-repo Zephyr module.
# Houses the custom input processor(s) used by the CLine38 shields.

if(CONFIG_ZMK_INPUT_PROCESSOR_WHEEL_KEYS)
    target_sources(app PRIVATE src/input_processor_wheel_keys.c)
endif()

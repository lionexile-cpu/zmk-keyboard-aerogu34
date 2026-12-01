# Aerogu34 レイヤー通知（現在レイヤー・電池を PC のトレイツールへ伝える）
if(CONFIG_AEROGU_LAYER_NOTIFY)
    zephyr_library()
    zephyr_library_sources(src/layer_notify.c)
endif()

idf_component_register(SRCS "src/storage.c"
                       INCLUDE_DIRS "include"
                       REQUIRES joltwallet__littlefs params_manager freertos time_sync
                               board_pins esp_partition log)
